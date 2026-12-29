#pragma once
#include <optional>
#include <string>
#include <vector>

#include "swoop/internal/problem.hpp"
#include "swoop/planner.hpp"

namespace swoop {

// Why a request cannot be planned.
struct Failure {
  PlanStatus status;
  std::string message;
};

// Copies the request into the boundary and checks it against the model's limits. Positions just
// outside a joint's range move to its end, and an unknown start acceleration is filled in.
std::optional<Failure> loadRequest(const RobotModel& model, const PlanRequest& request,
                                   Boundary& boundary);

// The model's limits with the request's scales applied, but never less than the speeds
// and accelerations that the start and goal themselves need.
std::vector<Limits> scaleLimits(const RobotModel& model, const PlanRequest& request,
                                const Boundary& boundary);

// Describes the first joint that cannot stop within its range, or returns an empty string.
std::string findOverrun(const RobotModel& model, const std::vector<Limits>& limits,
                        const Boundary& boundary);

// Sets the distance each pair must keep: its margin, or less if the start or goal is itself
// closer. Fails if a pair touches at either end.
std::optional<Failure> findFloors(const RobotModel& model, const Boundary& boundary,
                                  std::vector<double>& floors);

// Whether the arm is already at the goal, and nothing is moving.
bool isAtGoal(const Boundary& boundary);

}  // namespace swoop
