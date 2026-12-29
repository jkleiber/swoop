#pragma once
#include <random>
#include <vector>

#include "problem.hpp"

namespace trajopt {

// Initial guesses for the optimizer: paths, and the control points that follow them.

// Minimum travel time under the velocity and acceleration limits alone, with
// time to brake from the start velocity v0.
double moveTime(const std::vector<Limits>& limits, const VecX& v0, const VecX& from, const VecX& to);

// RRT-Connect in joint space, measured in time at full speed. Returns a
// shortcut waypoint path, or empty.
std::vector<VecX> findPath(const RobotModel& model, const std::vector<Limits>& limits,
                           const std::vector<double>& floors, const VecX& start, const VecX& goal,
                           std::mt19937& rng, Clock::time_point deadline);

// Straight line in joint space with a smoothstep profile.
MatX lineSeed(const VecX& from, const VecX& to, int segments);

// Follows the path, spending the minimum travel time on each leg. Sets
// travel_time to their sum.
MatX pathSeed(const std::vector<VecX>& path, const std::vector<Limits>& limits, const VecX& v0,
              int segments, double& travel_time);

}  // namespace trajopt
