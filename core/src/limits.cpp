#include "swoop/internal/limits.hpp"

#include <algorithm>
#include <cmath>

#include "swoop/internal/problem.hpp"

namespace swoop {

Validation validateLimits(const RobotModel& model, const Trajectory& traj) {
  const int n = model.numDofs();

  Validation v;
  v.position_violation = VecX::Zero(n);
  v.velocity = VecX::Zero(n);
  v.acceleration = VecX::Zero(n);
  v.jerk = VecX::Zero(n);
  v.voltage = VecX::Zero(n);
  v.stator_current = VecX::Zero(n);
  v.supply_current = VecX::Zero(n);

  // Sample the motion between knots as well as at them.
  Kinematics kin;
  VecX effort;
  constexpr int kSub = 4;
  const bool motors = std::any_of(model.dofs.begin(), model.dofs.end(),
                                  [](const Dof& d) { return d.motor.has_value(); });
  const double h = traj.dt();
  for (int k = 0; k <= traj.segments() * kSub; ++k) {
    const State s = traj.sample(k * h / kSub);
    if (motors) {
      model.forward(s.position, kin);
      model.inverseDynamics(kin, s.velocity, s.acceleration, effort);
    }

    for (int d = 0; d < n; ++d) {
      const Limits& l = model.dofs[d].limits;

      const double q = s.position[d];
      v.position_violation[d] = std::max({v.position_violation[d], l.lower - q, q - l.upper});
      v.velocity[d] = std::max(v.velocity[d], std::abs(s.velocity[d]) / l.velocity);
      v.acceleration[d] = std::max(v.acceleration[d], std::abs(s.acceleration[d]) / l.acceleration);

      if (const auto& m = model.dofs[d].motor) {
        const MotorPoint p = motorPoint(*m, effort[d], s.velocity[d]);

        // Ratios to the limits, so 1 means at the limit.
        const double voltage = std::abs(p.voltage) / m->max_voltage;
        const double stator = std::abs(p.current) / m->max_stator_current;
        const double supply = p.supply / m->max_supply_current;
        v.voltage[d] = std::max(v.voltage[d], voltage);
        v.stator_current[d] = std::max(v.stator_current[d], stator);
        v.supply_current[d] = std::max(v.supply_current[d], supply);
      }
    }
  }

  // Jerk is constant within a segment, so it needs no sampling.
  const MatX& c = traj.controlPoints();
  if (h > 0) {
    for (int i = 0; i < traj.segments(); ++i) {
      for (int d = 0; d < n; ++d) {
        const double third_difference = c(d, i + 3) - 3 * c(d, i + 2) + 3 * c(d, i + 1) - c(d, i);
        const double jerk = third_difference / (h * h * h);
        v.jerk[d] = std::max(v.jerk[d], std::abs(jerk) / model.dofs[d].limits.jerk);
      }
    }
  }

  // Sets the message for the first ratio above 1. Later calls do nothing.
  v.within_limits = true;
  auto check = [&](const VecX& ratio, const char* what) {
    int d;
    const double r = ratio.maxCoeff(&d);
    if (r <= 1 + kLimitTolerance || !v.within_limits) {
      return;
    }
    v.within_limits = false;
    const int percentage = static_cast<int>(std::lround(100 * r));
    v.message = model.dofs[d].name + " exceeds its " + what + " limit (" + std::to_string(percentage) + "%)";
  };
  int d;
  if (v.position_violation.maxCoeff(&d) > kPositionTolerance) {
    v.within_limits = false;
    v.message = model.dofs[d].name + " leaves its position range";
  }

  check(v.velocity, "velocity");
  check(v.acceleration, "acceleration");
  check(v.jerk, "jerk");
  check(v.voltage, "voltage");
  check(v.stator_current, "stator current");
  check(v.supply_current, "supply current");
  return v;
}

double severity(const RobotModel& model, const Validation& v, double slack) {
  double worst = -slack / 0.05;
  for (int d = 0; d < model.numDofs(); ++d) {
    const Limits& l = model.dofs[d].limits;
    worst = std::max(worst, 10 * v.position_violation[d] / (l.upper - l.lower));
    for (const VecX* ratio : {&v.velocity, &v.acceleration, &v.jerk, &v.voltage, &v.stator_current, &v.supply_current}) {
      worst = std::max(worst, (*ratio)[d] - 1);
    }
  }
  return worst;
}

}  // namespace swoop
