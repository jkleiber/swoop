#pragma once
#include <vector>

#include "swoop/internal/problem.hpp"
#include "swoop/planner.hpp"

namespace swoop {

// What a collision check of a whole motion found. A pair's floor is the distance it must keep, and
// its slack is its distance minus its floor.
struct ClearanceResult {
  bool clear = true;

  // Where the slack was smallest.
  int pair = -1;
  double time = 0;

  // Smallest slack, overall and of each pair. Over 5 cm it is only a lower bound.
  double slack = kInf;
  std::vector<double> pair_slack;
};

// The checks below take one floor per pair, in the order of RobotModel::pairs.

// Quick check for search only: may miss grazing contact of up to ~5 mm.
ClearanceResult checkLine(const RobotModel& model, const std::vector<double>& floors,
                          const VecX& start, const VecX& end);

// Looks between the knots too, and cannot step over a thin shape as long as the motion stays within
// the joints' ranges.
ClearanceResult checkTrajectory(const RobotModel& model, const std::vector<double>& floors,
                                const Trajectory& trajectory);

// Checks the motion of every joint braking from the start state as hard as its
// acceleration limit allows.
ClearanceResult checkBraking(const RobotModel& model, const std::vector<double>& floors,
                             const std::vector<Limits>& limits, const Boundary& boundary);

// Copies the result into the validation, with the exact distance of the closest pair, and a message
// if it has none yet.
void recordClearance(const RobotModel& model, const Trajectory& trajectory,
                     const ClearanceResult& clearance, Validation& validation);

}  // namespace swoop
