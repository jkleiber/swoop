#pragma once
#include <random>
#include <vector>

#include "swoop/internal/problem.hpp"

namespace swoop {

// RRT-Connect in joint space, measured in time at full speed. Returns a
// shortcut waypoint path, or empty.
std::vector<VecX> findPath(const RobotModel& model, const std::vector<Limits>& limits,
                           const std::vector<double>& floors, const VecX& start, const VecX& goal,
                           std::mt19937& rng, Clock::time_point deadline);

}  // namespace swoop
