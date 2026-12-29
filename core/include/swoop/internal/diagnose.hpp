#pragma once
#include <string>
#include <vector>

#include "swoop/internal/problem.hpp"

namespace swoop {

// A ratio as a whole percentage, such as "120%".
std::string percent(double ratio);

// Explains a failed plan by its root cause, or returns an empty string if there
// is no recognisable one. The optimizer spreads a violation over whatever is
// cheapest, so the limit its last attempt broke may have nothing to do with the
// real problem.
std::string diagnose(const RobotModel& model, const std::vector<Limits>& limits,
                     const std::vector<double>& floors, const Boundary& boundary);

}  // namespace swoop
