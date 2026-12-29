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
                     const std::vector<double>& floors, const Boundary& bc) {
  const int n = model.numDofs();

  // Returns a message if a motor exceeds a limit while holding the arm still at q.
  auto cannotHold = [&](const VecX& q, const char* where) -> std::string {
    VecX effort;
    model.inverseDynamics(model.forward(q), VecX::Zero(n), VecX::Zero(n), effort);

    double worst = 1 + kLimitTolerance;
    std::string out;
    for (int d = 0; d < n; ++d) {
      if (!model.dofs[d].motor) {
        continue;
      }

      const Motor& m = *model.dofs[d].motor;
      const MotorPoint p = motorPoint(m, effort[d], 0);
      const std::pair<double, const char*> uses[] = {
          {std::abs(p.current) / m.max_stator_current, "stator current"},
          {p.supply / m.max_supply_current, "supply current"},
          {std::abs(p.voltage) / m.max_voltage, "voltage"}};

      for (const auto& [ratio, what] : uses) {
        if (ratio > worst) {
          worst = ratio;
          out = model.dofs[d].name + " is too weak to hold still at the " + where + ": it needs " +
                percent(ratio) + " of its " + what + " limit";
        }
      }
    }
    return out;
  };

  // Check the start and the goal, if the arm is at rest there.
  if (bc.v0.isZero(1e-9)) {
    if (auto m = cannotHold(bc.q0, "start"); !m.empty()) {
      return m;
    }
  }
  if (bc.v1.isZero(1e-9)) {
    if (auto m = cannotHold(bc.q1, "goal"); !m.empty()) {
      return m;
    }
  }

  const ClearanceResult braking = checkBraking(model, floors, limits, bc);
  if (!braking.clear) {
    return "moving too fast at the start: even at full braking, " + model.pairName(braking.pair) +
           " come too close";
  }
  return {};
}

}  // namespace swoop
