#include "swoop/internal/request.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "swoop/internal/limits.hpp"

namespace swoop {
namespace {

Failure invalid(std::string message) { return {PlanStatus::InvalidRequest, std::move(message)}; }

// Copies the request into the boundary. Omitted optional vectors become zero. Returns false if a
// vector has the wrong size or a value that is not finite.
bool loadStates(const PlanRequest& request, int joint_count, Boundary& boundary) {
  auto load = [&](const VecX& given, VecX& out, bool optional) {
    const bool omitted = optional && given.size() == 0;
    out = given;
    if (omitted) {
      out = VecX::Zero(joint_count);
    }
    return out.size() == joint_count && out.allFinite();
  };

  const bool start_ok = load(request.start_position, boundary.start_position, false) &&
                        load(request.start_velocity, boundary.start_velocity, true) &&
                        load(request.start_acceleration, boundary.start_acceleration, true);
  const bool goal_ok = load(request.goal_position, boundary.goal_position, false) &&
                       load(request.goal_velocity, boundary.goal_velocity, true);
  return start_ok && goal_ok;
}

// Distance from the start to the end of travel, in the direction the joint is moving.
double roomToStop(const Limits& limits, const Boundary& boundary, int joint) {
  if (boundary.start_velocity[joint] > 0) {
    return limits.upper - boundary.start_position[joint];
  }
  return boundary.start_position[joint] - limits.lower;
}

// Checks one joint of the boundary state against its limits. Moves positions just outside the
// range to its end, and fills in an unknown start acceleration.
std::optional<Failure> prepareJoint(const Dof& dof, int joint, bool acceleration_known,
                                    Boundary& boundary) {
  const Limits& limits = dof.limits;
  double& start_position = boundary.start_position[joint];
  double& goal_position = boundary.goal_position[joint];
  const double start_velocity = boundary.start_velocity[joint];
  double& start_acceleration = boundary.start_acceleration[joint];

  // Absorb encoder noise at the ends of travel, but reject real violations.
  const double start_tolerance = 1e-3 * (limits.upper - limits.lower);
  if (goal_position < limits.lower - kPositionTolerance ||
      goal_position > limits.upper + kPositionTolerance) {
    return invalid("goal position of " + dof.name + " is outside its range");
  }
  if (start_position < limits.lower - start_tolerance ||
      start_position > limits.upper + start_tolerance) {
    return invalid("start position of " + dof.name + " is outside its range");
  }
  start_position = std::clamp(start_position, limits.lower, limits.upper);
  goal_position = std::clamp(goal_position, limits.lower, limits.upper);

  const double top_speed = limits.velocity * (1 + kLimitTolerance);
  if (std::abs(start_velocity) > top_speed || std::abs(boundary.goal_velocity[joint]) > top_speed) {
    return invalid("start or goal velocity of " + dof.name + " exceeds its limit");
  }

  // Unknown acceleration: assume the joint is already braking just enough to stop within its
  // range. Assuming zero would make a joint near the end of travel overrun.
  if (!acceleration_known && start_velocity != 0) {
    const double room = std::max(roomToStop(limits, boundary, joint), 1e-9);
    const double braking =
        std::min(start_velocity * start_velocity / (2 * room), limits.acceleration);
    start_acceleration = -std::copysign(braking, start_velocity);
  }
  if (std::abs(start_acceleration) > limits.acceleration * (1 + kLimitTolerance)) {
    return invalid("start acceleration of " + dof.name + " exceeds its limit");
  }
  return {};
}

}  // namespace

std::optional<Failure> loadRequest(const RobotModel& model, const PlanRequest& request,
                                   Boundary& boundary) {
  const int joint_count = model.numDofs();
  if (!loadStates(request, joint_count, boundary)) {
    return invalid("every state vector needs " + std::to_string(joint_count) + " finite values");
  }

  auto valid_scale = [](double scale) { return scale > 0 && scale <= 1; };
  if (!valid_scale(request.velocity_scale) || !valid_scale(request.acceleration_scale)) {
    return invalid("velocity_scale and acceleration_scale must be in (0, 1]");
  }

  const bool acceleration_known = request.start_acceleration.size() > 0;
  for (int joint = 0; joint < joint_count; ++joint) {
    if (auto failure = prepareJoint(model.dofs[joint], joint, acceleration_known, boundary)) {
      return failure;
    }
  }
  return {};
}

std::vector<Limits> scaleLimits(const RobotModel& model, const PlanRequest& request,
                                const Boundary& boundary) {
  std::vector<Limits> scaled = jointLimits(model);
  for (int joint = 0; joint < model.numDofs(); ++joint) {
    Limits& limits = scaled[joint];
    limits.velocity = std::max({limits.velocity * request.velocity_scale,
                                std::abs(boundary.start_velocity[joint]),
                                std::abs(boundary.goal_velocity[joint])});
    limits.acceleration = std::max(limits.acceleration * request.acceleration_scale,
                                   std::abs(boundary.start_acceleration[joint]));
  }
  return scaled;
}

std::string findOverrun(const RobotModel& model, const std::vector<Limits>& limits,
                        const Boundary& boundary) {
  for (int joint = 0; joint < model.numDofs(); ++joint) {
    const double velocity = boundary.start_velocity[joint];
    const double needed = velocity * velocity / (2 * limits[joint].acceleration);
    const double room = roomToStop(limits[joint], boundary, joint);
    if (needed > room + kPositionTolerance) {
      return model.dofs[joint].name +
             " is moving too fast at the start to stop within its range: it needs " +
             percent(needed / std::max(room, 1e-9)) + " of the distance left";
    }
  }
  return {};
}

std::optional<Failure> findFloors(const RobotModel& model, const Boundary& boundary,
                                  std::vector<double>& floors) {
  const Kinematics start_kin = model.forward(boundary.start_position);
  const Kinematics goal_kin = model.forward(boundary.goal_position);
  for (int pair = 0; pair < static_cast<int>(model.pairs.size()); ++pair) {
    const double margin = model.pairs[pair].margin;
    const double start_distance = model.pairDistance(pair, start_kin, margin + 0.01).value;
    const double goal_distance = model.pairDistance(pair, goal_kin, margin + 0.01).value;

    if (start_distance <= 0) {
      return Failure{PlanStatus::StartInCollision, model.pairName(pair) + " collide at the start"};
    }
    if (goal_distance <= 0) {
      return Failure{PlanStatus::GoalInCollision, model.pairName(pair) + " collide at the goal"};
    }
    floors.push_back(std::min({margin, start_distance, goal_distance}));
  }
  return {};
}

bool isAtGoal(const Boundary& boundary) {
  const VecX delta = boundary.goal_position - boundary.start_position;
  return delta.cwiseAbs().maxCoeff() < 1e-9 && boundary.start_velocity.isZero(1e-9) &&
         boundary.start_acceleration.isZero(1e-9) && boundary.goal_velocity.isZero(1e-9);
}

}  // namespace swoop
