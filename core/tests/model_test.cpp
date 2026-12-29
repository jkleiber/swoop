#include <gtest/gtest.h>

#include <random>

#include "trajopt/config.hpp"

using namespace trajopt;

namespace {

std::mt19937 rng{3};
VecX randomVec(int n, double lo, double hi) {
  std::uniform_real_distribution<double> u(lo, hi);
  return VecX::NullaryExpr(n, [&](auto) { return u(rng); });
}
VecX randomConfig(const RobotModel& m) {
  VecX q = randomVec(m.numDofs(), 0, 1);
  for (int d = 0; d < m.numDofs(); ++d) {
    q[d] = m.dofs[d].limits.lower + q[d] * (m.dofs[d].limits.upper - m.dofs[d].limits.lower);
  }
  return q;
}
RobotModel example(const char* file) {
  return loadConfigFile(std::string(ROBOTS_DIR) + "/" + file).model;
}

// Kinetic energy (by finite differences of the poses) and potential energy.
std::pair<double, double> energy(const RobotModel& m, const VecX& q, const VecX& qd) {
  constexpr double e = 1e-6;

  // Poses at -e and +e seconds, for finite differences.
  const Kinematics a = m.forward(q - e * qd);
  const Kinematics k = m.forward(q);
  const Kinematics b = m.forward(q + e * qd);
  double ke = 0;
  double pe = 0;
  for (size_t i = 0; i < m.stages.size(); ++i) {
    const Stage& s = m.stages[i];
    const Vec3 v = (b.bodies[i + 1] * s.com - a.bodies[i + 1] * s.com) / (2 * e);
    const Mat3 W = k.bodies[i + 1].R.transpose() * (b.bodies[i + 1].R - a.bodies[i + 1].R) / (2 * e);
    const Vec3 w(W(2, 1), W(0, 2), W(1, 0));
    ke += 0.5 * s.mass * v.squaredNorm() + 0.5 * w.dot(s.inertia * w);
    pe -= s.mass * m.gravity.dot(k.bodies[i + 1] * s.com);
  }

  for (int d = 0; d < m.numDofs(); ++d) {
    if (const auto& mo = m.dofs[d].motor) {
      ke += 0.5 * mo->count * mo->rotor_inertia * std::pow(mo->gearing * qd[d], 2);
    }
  }
  return {ke, pe};
}

}  // namespace

TEST(Model, FollowerStageMovesWithLeader) {
  const RobotModel m = example("elevator_arm.json");
  ASSERT_EQ(m.numDofs(), 3);

  VecX q(3);
  q << 0.5, 0, 0;
  const Kinematics k = m.forward(q);
  EXPECT_NEAR(k.bodies[1].p.z(), 0.7, 1e-12);  // first stage: 0.2 + 0.5
  EXPECT_NEAR(k.bodies[2].p.z(), 1.3, 1e-12);  // carriage moves twice as far
}

TEST(Model, StaticEffortSupportsGravity) {
  const RobotModel m = example("elevator_arm.json");
  const VecX q = VecX::Zero(3);
  const VecX zero = VecX::Zero(3);

  // At rest, effort must equal the gravity load.
  VecX effort;
  m.inverseDynamics(m.forward(q), zero, zero, effort);
  constexpr double g = 9.81;
  EXPECT_NEAR(effort[0], g * (3.0 + 2 * (2.0 + 2.5 + 1.5)), 1e-9);  // carriage has 2:1 travel
  EXPECT_NEAR(effort[1], g * (2.5 * 0.25 + 1.5 * 0.65), 1e-9);
  EXPECT_NEAR(effort[2], g * 1.5 * 0.10, 1e-9);
}

TEST(Model, ActuatorPowerEqualsRateOfEnergyChange) {
  RobotModel m = example("elevator_arm.json");
  m.dofs[1].motor->rotor_inertia = 1e-4;

  // A non-diagonal inertia and skew axis exercise every gyroscopic term.
  m.stages[3].axis = Vec3(0.3, -1, 0.5);
  m.stages[3].inertia << 0.03, 0.004, 0.002, 0.004, 0.02, 0.001, 0.002, 0.001, 0.04;
  m.finalize();

  for (int i = 0; i < 100; ++i) {
    const VecX q = randomConfig(m);
    const VecX qd = randomVec(3, -3, 3);
    const VecX qdd = randomVec(3, -20, 20);
    VecX effort;
    m.inverseDynamics(m.forward(q), qd, qdd, effort);

    // effort * velocity must equal the rate of change of total energy.
    constexpr double h = 1e-4;
    auto total = [&](double t) {
      const auto [ke, pe] = energy(m, q + t * qd + 0.5 * t * t * qdd, qd + t * qdd);
      return ke + pe;
    };
    const double power = (total(h) - total(-h)) / (2 * h);
    EXPECT_NEAR(effort.dot(qd), power, 1e-3 * (1 + std::abs(power)));
  }
}

TEST(Model, DistanceGradientMatchesFiniteDifference) {
  for (const char* file : {"elevator_arm.json", "six_axis.json"}) {
    const RobotModel m = example(file);
    int checked = 0;
    int bad = 0;
    for (int i = 0; i < 400; ++i) {
      const VecX q = randomConfig(m);
      const Kinematics kin = m.forward(q);
      for (int p = 0; p < static_cast<int>(m.pairs.size()); ++p) {
        const Distance d = m.pairDistance(p, kin);
        VecX g = VecX::Zero(m.numDofs());
        VecX fd = g;
        m.addDistanceGradient(p, kin, d, 1.0, g);

        for (int j = 0; j < m.numDofs(); ++j) {
          VecX a = q;
          VecX b = q;
          a[j] -= 1e-6;
          b[j] += 1e-6;
          fd[j] = (m.pairDistance(p, m.forward(b)).value - m.pairDistance(p, m.forward(a)).value) / 2e-6;
        }
        ++checked;
        bad += (g - fd).norm() > 1e-3;
      }
    }

    // Distance has kinks (e.g. switching contact face); they must be rare.
    EXPECT_LT(bad, checked / 200) << file << ": " << bad << " of " << checked;
  }
}

TEST(Model, PairRateBoundsDistanceChange) {
  for (const char* file : {"elevator_arm.json", "six_axis.json"}) {
    const RobotModel m = example(file);
    for (int i = 0; i < 2000; ++i) {
      const VecX a = randomConfig(m);
      const VecX b = a + 0.05 * (randomConfig(m) - a);
      const Kinematics ka = m.forward(a);
      const Kinematics kb = m.forward(b);

      // No pair may change by more than its rate allows.
      for (int p = 0; p < static_cast<int>(m.pairs.size()); ++p) {
        const double change = std::abs(m.pairDistance(p, kb).value - m.pairDistance(p, ka).value);
        ASSERT_LE(change, m.pairRate(p).dot((b - a).cwiseAbs()) + 1e-7) << m.pairName(p);
      }
    }
  }
}
