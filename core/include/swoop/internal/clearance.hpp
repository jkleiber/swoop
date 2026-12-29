#pragma once
#include <vector>

#include "swoop/internal/problem.hpp"
#include "swoop/planner.hpp"

namespace swoop {

// Collision checks of a whole motion. floors[i] is the distance pair i must keep.
struct ClearanceResult {
  bool clear = true;
  int pair = -1;  // closest pair relative to its floor
  double distance = kInf;
  double time = 0;
  double slack = kInf;  // distance - floor at that point
  std::vector<double> pair_slack;
};

// Quick check for search only: may miss grazing contact of up to ~5 mm.
ClearanceResult checkLine(const RobotModel& model, const std::vector<double>& floors,
                          const VecX& start, const VecX& end);

ClearanceResult checkTrajectory(const RobotModel& model, const std::vector<double>& floors,
                                const Trajectory& traj);

// Checks the motion of every joint braking from the start state as hard as its
// acceleration limit allows.
ClearanceResult checkBraking(const RobotModel& model, const std::vector<double>& floors,
                             const std::vector<Limits>& limits, const Boundary& boundary);

// Copies the result into the validation, with a message if it has none yet.
void recordClearance(const RobotModel& model, const ClearanceResult& clearance,
                     Validation& validation);

}  // namespace swoop
