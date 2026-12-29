#pragma once
#include <vector>

#include "swoop/internal/problem.hpp"
#include "swoop/planner.hpp"

namespace swoop {

// Improves the control points and segment time in place, and returns the
// number of Newton steps. The result may break limits: the caller must validate it.
int optimize(const RobotModel& model, const PlannerOptions& options, const Boundary& boundary,
             const std::vector<Limits>& limits, const std::vector<double>& floors,
             Clock::time_point deadline, MatX& points, double& segment_time);

}  // namespace swoop
