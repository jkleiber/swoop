#include "swoop/internal/limits.hpp"

#include <algorithm>
#include <cmath>

#include "swoop/internal/problem.hpp"

namespace swoop {

std::string percent(double ratio) {
  const long rounded = std::lround(100 * std::min(ratio, 1e6));
  return std::to_string(rounded) + "%";
}

std::vector<Limits> jointLimits(const RobotModel& model) {
  std::vector<Limits> limits;
  for (const Dof& dof : model.dofs) {
    limits.push_back(dof.limits);
  }
  return limits;
}

Validation validateLimits(const RobotModel& model, const std::vector<Limits>& limits,
                          const Trajectory& trajectory) {
  const int joint_count = model.numDofs();

  Validation validation;
  validation.position_violation = VecX::Zero(joint_count);
  validation.velocity = VecX::Zero(joint_count);
  validation.acceleration = VecX::Zero(joint_count);
  validation.jerk = VecX::Zero(joint_count);
  validation.voltage = VecX::Zero(joint_count);
  validation.stator_current = VecX::Zero(joint_count);
  validation.supply_current = VecX::Zero(joint_count);

  auto raise = [](double& peak, double value) { peak = std::max(peak, value); };
  const double segment_time = trajectory.segmentTime();
  const bool has_motors = model.hasMotors();
  Kinematics kin;
  VecX effort;

  // Position, velocity and motor load can peak between knots, so look there too.
  constexpr int kSamplesPerSegment = 4;
  for (int i = 0; i <= trajectory.segments() * kSamplesPerSegment; ++i) {
    const State state = trajectory.sample(i * segment_time / kSamplesPerSegment);
    if (has_motors) {
      model.forward(state.position, kin);
      model.inverseDynamics(kin, state.velocity, state.acceleration, effort);
    }

    for (int joint = 0; joint < joint_count; ++joint) {
      const Limits& joint_limits = limits[joint];
      const double position = state.position[joint];
      const double velocity = state.velocity[joint];
      const double acceleration = state.acceleration[joint];
      raise(validation.position_violation[joint], joint_limits.lower - position);
      raise(validation.position_violation[joint], position - joint_limits.upper);
      raise(validation.velocity[joint], std::abs(velocity) / joint_limits.velocity);
      raise(validation.acceleration[joint], std::abs(acceleration) / joint_limits.acceleration);

      if (const auto& motor = model.dofs[joint].motor) {
        const MotorPoint operating_point = motorPoint(*motor, effort[joint], velocity);
        raise(validation.voltage[joint], std::abs(operating_point.voltage) / motor->max_voltage);
        raise(validation.stator_current[joint],
              std::abs(operating_point.current) / motor->max_stator_current);

        // Not the absolute value: feeding current back to the battery is not limited.
        raise(validation.supply_current[joint], operating_point.supply / motor->max_supply_current);
      }
    }
  }

  // Jerk is constant within a segment, so it needs no sampling.
  const MatX& points = trajectory.controlPoints();
  if (segment_time > 0) {
    for (int i = 0; i < trajectory.segments(); ++i) {
      for (int joint = 0; joint < joint_count; ++joint) {
        const double third_difference = points(joint, i + 3) - 3 * points(joint, i + 2) +
                                        3 * points(joint, i + 1) - points(joint, i);
        const double jerk = third_difference / (segment_time * segment_time * segment_time);
        raise(validation.jerk[joint], std::abs(jerk) / limits[joint].jerk);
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
    validation.message =
        model.dofs[joint].name + " exceeds its " + what + " limit (" + percent(worst) + ")";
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
