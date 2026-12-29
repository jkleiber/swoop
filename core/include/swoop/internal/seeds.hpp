#pragma once
#include <vector>

#include "swoop/internal/problem.hpp"

namespace swoop {

// Initial guesses for the optimizer: control points that follow a line or a path.

// Minimum travel time under the velocity and acceleration limits alone, with
// time to brake from the start velocity v0.
double moveTime(const std::vector<Limits>& limits, const VecX& v0, const VecX& from, const VecX& to);

// Straight line in joint space with a smoothstep profile.
MatX lineSeed(const VecX& from, const VecX& to, int segments);

// Follows the path, spending the minimum travel time on each leg. Sets
// travel_time to their sum.
MatX pathSeed(const std::vector<VecX>& path, const std::vector<Limits>& limits, const VecX& v0,
              int segments, double& travel_time);

}  // namespace swoop
