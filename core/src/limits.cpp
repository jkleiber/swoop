#include "swoop/internal/limits.hpp"

#include <algorithm>
#include <cmath>

#include "swoop/internal/problem.hpp"

namespace swoop {

Validation validateLimits(const RobotModel& model, const Trajectory& traj) {
  const int joint_count = model.numDofs();

  Validation validation;
  validation.position_violation = VecX::Zero(joint_count);
  validation.velocity = VecX::Zero(joint_count);
  validation.acceleration = VecX::Zero(joint_count);
  validation.jerk = VecX::Zero(joint_count);
  validation.voltage = VecX::Zero(joint_count);
  validation.stator_current = VecX::Zero(joint_count);
  validation.supply_current = VecX::Zero(joint_count);

  // Sample the motion between knots as well as at them.
  Kinematics kin;
  VecX effort;
  constexpr int kSub = 4;
  const bool motors = std::any_of(model.dofs.begin(), model.dofs.end(),
                                  [](const Dof& dof) { return dof.motor.has_value(); });
  const double segment_time = traj.segmentTime();
  for (int k = 0; k <= traj.segments() * kSub; ++k) {
    const State state = traj.sample(k * segment_time / kSub);
    if (motors) {
      model.forward(state.position, kin);
      model.inverseDynamics(kin, state.velocity, state.acceleration, effort);
    }

    for (int joint = 0; joint < joint_count; ++joint) {
      const Limits& limits = model.dofs[joint].limits;

      const double position = state.position[joint];
      validation.position_violation[joint] = std::max(
          {validation.position_violation[joint], limits.lower - position, position - limits.upper});
      validation.velocity[joint] =
          std::max(validation.velocity[joint], std::abs(state.velocity[joint]) / limits.velocity);
      validation.acceleration[joint] =
          std::max(validation.acceleration[joint],
                   std::abs(state.acceleration[joint]) / limits.acceleration);

      if (const auto& motor = model.dofs[joint].motor) {
        const MotorPoint operating_point = motorPoint(*motor, effort[joint], state.velocity[joint]);

        // Ratios to the limits, so 1 means at the limit.
        const double voltage = std::abs(operating_point.voltage) / motor->max_voltage;
        const double stator = std::abs(operating_point.current) / motor->max_stator_current;
        const double supply = operating_point.supply / motor->max_supply_current;
        validation.voltage[joint] = std::max(validation.voltage[joint], voltage);
        validation.stator_current[joint] = std::max(validation.stator_current[joint], stator);
        validation.supply_current[joint] = std::max(validation.supply_current[joint], supply);
      }
    }
  }

  // Jerk is constant within a segment, so it needs no sampling.
  const MatX& points = traj.controlPoints();
  if (segment_time > 0) {
    for (int i = 0; i < traj.segments(); ++i) {
      for (int joint = 0; joint < joint_count; ++joint) {
        const double third_difference = points(joint, i + 3) - 3 * points(joint, i + 2) +
                                        3 * points(joint, i + 1) - points(joint, i);
        const double jerk = third_difference / (segment_time * segment_time * segment_time);
        validation.jerk[joint] =
            std::max(validation.jerk[joint], std::abs(jerk) / model.dofs[joint].limits.jerk);
      }
    }
  }

  // Sets the message for the first ratio above 1. Later calls do nothing.
  validation.within_limits = true;
  auto check = [&](const VecX& ratio, const char* what) {
    int joint;
    const double worst = ratio.maxCoeff(&joint);
    if (worst <= 1 + kLimitTolerance || !validation.within_limits) {
      return;
    }
    validation.within_limits = false;
    const int percentage = static_cast<int>(std::lround(100 * worst));
    validation.message = model.dofs[joint].name + " exceeds its " + what + " limit (" +
                         std::to_string(percentage) + "%)";
  };
  int joint;
  if (validation.position_violation.maxCoeff(&joint) > kPositionTolerance) {
    validation.within_limits = false;
    validation.message = model.dofs[joint].name + " leaves its position range";
  }

  check(validation.velocity, "velocity");
  check(validation.acceleration, "acceleration");
  check(validation.jerk, "jerk");
  check(validation.voltage, "voltage");
  check(validation.stator_current, "stator current");
  check(validation.supply_current, "supply current");
  return validation;
}

double severity(const RobotModel& model, const Validation& validation, double slack) {
  double worst = -slack / 0.05;
  for (int joint = 0; joint < model.numDofs(); ++joint) {
    const Limits& limits = model.dofs[joint].limits;
    worst =
        std::max(worst, 10 * validation.position_violation[joint] / (limits.upper - limits.lower));
    for (const VecX* ratio :
         {&validation.velocity, &validation.acceleration, &validation.jerk, &validation.voltage,
          &validation.stator_current, &validation.supply_current}) {
      worst = std::max(worst, (*ratio)[joint] - 1);
    }
  }
  return worst;
}

}  // namespace swoop
