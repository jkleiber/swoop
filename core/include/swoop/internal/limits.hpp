#pragma once
#include <string>
#include <vector>

#include "swoop/planner.hpp"

namespace swoop {

struct MotorPoint {
  double current, voltage, supply;
};

// Operating point of one motor for a joint effort and velocity.
inline MotorPoint motorPoint(const Motor& motor, double effort, double velocity) {
  const double current =
      effort / (motor.count * motor.torque_constant * motor.gearing * motor.efficiency);
  const double voltage =
      current * motor.resistance + velocity * motor.gearing / motor.velocity_constant;
  return {current, voltage, voltage * current / motor.bus_voltage};
}

// A ratio as a whole percentage, such as "120%". Stops at 100000000%.
std::string percent(double ratio);

// The model's own limits, one per joint.
std::vector<Limits> jointLimits(const RobotModel& model);

// Checks a motion against these limits and the model's motors. Fills in every peak and
// within_limits. The collision fields are left alone.
Validation validateLimits(const RobotModel& model, const std::vector<Limits>& limits,
                          const Trajectory& trajectory);

// How far a trajectory is from acceptable; 1 is about 100% over some limit.
// slack is the smallest distance minus floor over all pairs, in metres.
double severity(const RobotModel& model, const Validation& validation, double slack);

}  // namespace swoop
