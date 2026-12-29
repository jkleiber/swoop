#pragma once

#include "trajopt/planner.hpp"

namespace trajopt {

struct MotorPoint {
  double current, voltage, supply;
};

// Operating point of one motor for a joint effort and velocity.
inline MotorPoint motorPoint(const Motor& m, double effort, double velocity) {
  const double current = effort / (m.count * m.kt * m.gearing * m.efficiency);
  const double voltage = current * m.resistance + velocity * m.gearing / m.kv;
  return {current, voltage, voltage * current / m.bus_voltage};
}

// Fills in every peak and within_limits. The collision fields are left alone.
Validation validateLimits(const RobotModel& model, const Trajectory& traj);

// How far a trajectory is from acceptable; 1 is about 100% over some limit.
// slack is the smallest distance minus floor over all pairs, in metres.
double severity(const RobotModel& model, const Validation& v, double slack);

}  // namespace trajopt
