#pragma once
#include <string>
#include <vector>

#include "swoop/internal/clearance.hpp"
#include "swoop/internal/problem.hpp"
#include "swoop/planner.hpp"

namespace swoop {

// Optimizes one seed after another, and keeps the shortest motion that passes every check.
class Attempts {
 public:
  // The limits are the model's, with the request's scales applied.
  Attempts(const RobotModel& model, const PlannerOptions& options, const Boundary& boundary,
           const std::vector<Limits>& limits, const std::vector<double>& floors,
           Clock::time_point deadline);

  int seeds = 0;
  int iterations = 0;
  std::string failure = "optimizer did not reach a feasible trajectory";

  // Optimizes one first guess, given its control points and duration in seconds.
  void run(MatX points, double duration);

  // Both are empty until an attempt succeeds.
  const Trajectory& trajectory() const { return best().trajectory; }
  Validation validation() const;

 private:
  struct Motion {
    Trajectory trajectory;
    ClearanceResult clearance;
  };

  const Motion& best() const {
    return within_scale_.trajectory.empty() ? over_scale_ : within_scale_;
  }

  // Slows the motion down to the limits and checks it. Returns whether it passed. If so, keeps it
  // if it is the shortest; if not, keeps the reason if this is the least severe failure.
  bool check(MatX points, double segment_time, const std::vector<Limits>& limits, Motion& shortest);

  const RobotModel& model_;
  const PlannerOptions& options_;
  const Boundary& boundary_;
  const std::vector<Limits>& limits_;
  const std::vector<double>& floors_;
  Clock::time_point deadline_;
  std::vector<Limits> model_limits_, scaled_limits_;
  bool may_exceed_scale_ = false;

  Motion within_scale_, over_scale_;
  double least_severity_ = kInf;
};

}  // namespace swoop
