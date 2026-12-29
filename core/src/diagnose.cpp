#include "swoop/internal/diagnose.hpp"

#include <algorithm>
#include <cmath>

#include "swoop/internal/clearance.hpp"
#include "swoop/internal/limits.hpp"

namespace swoop {

std::string percent(double ratio) {
  const long rounded = std::lround(100 * std::min(ratio, 1e6));
  return std::to_string(rounded) + "%";
}

std::string diagnose(const RobotModel& model, const std::vector<Limits>& limits,
                     const std::vector<double>& floors, const Boundary& boundary) {
  const int joint_count = model.numDofs();

  // Returns a message if a motor exceeds a limit while holding the arm still at the pose.
  auto cannot_hold = [&](const VecX& pose, const char* where) -> std::string {
    VecX effort;
    model.inverseDynamics(model.forward(pose), VecX::Zero(joint_count), VecX::Zero(joint_count),
                          effort);

    double worst = 1 + kLimitTolerance;
    std::string out;
    for (int joint = 0; joint < joint_count; ++joint) {
      if (!model.dofs[joint].motor) {
        continue;
      }

      const Motor& motor = *model.dofs[joint].motor;
      const MotorPoint operating_point = motorPoint(motor, effort[joint], 0);
      const std::pair<double, const char*> uses[] = {
          {std::abs(operating_point.current) / motor.max_stator_current, "stator current"},
          {operating_point.supply / motor.max_supply_current, "supply current"},
          {std::abs(operating_point.voltage) / motor.max_voltage, "voltage"}};

      for (const auto& [ratio, what] : uses) {
        if (ratio > worst) {
          worst = ratio;
          out = model.dofs[joint].name + " is too weak to hold still at the " + where +
                ": it needs " + percent(ratio) + " of its " + what + " limit";
        }
      }
    }
    return out;
  };

  // Check the start and the goal, if the arm is at rest there.
  if (boundary.start_velocity.isZero(1e-9)) {
    if (auto message = cannot_hold(boundary.start_position, "start"); !message.empty()) {
      return message;
    }
  }
  if (boundary.goal_velocity.isZero(1e-9)) {
    if (auto message = cannot_hold(boundary.goal_position, "goal"); !message.empty()) {
      return message;
    }
  }

  const ClearanceResult braking = checkBraking(model, floors, limits, boundary);
  if (!braking.clear) {
    return "moving too fast at the start: even at full braking, " + model.pairName(braking.pair) +
           " come too close";
  }
  return {};
}

}  // namespace swoop
