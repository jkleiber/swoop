#include <gtest/gtest.h>

#include <functional>
#include <random>
#include <stdexcept>

#include "swoop/config.hpp"

using namespace swoop;

namespace {

std::mt19937 rng{3};
VecX randomVec(int size, double low, double high) {
  std::uniform_real_distribution<double> uniform(low, high);
  return VecX::NullaryExpr(size, [&](auto) { return uniform(rng); });
}
VecX randomConfig(const RobotModel& model) {
  VecX position = randomVec(model.numDofs(), 0, 1);
  for (int joint = 0; joint < model.numDofs(); ++joint) {
    position[joint] =
        model.dofs[joint].limits.lower +
        position[joint] * (model.dofs[joint].limits.upper - model.dofs[joint].limits.lower);
  }
  return position;
}
RobotModel example(const char* file) {
  return loadConfigFile(std::string(ROBOTS_DIR) + "/" + file).model;
}

// Kinetic energy (by finite differences of the poses) and potential energy.
std::pair<double, double> energy(const RobotModel& model, const VecX& position,
                                 const VecX& velocity) {
  constexpr double kTimeStep = 1e-6;

  // Poses one time step before and after, for finite differences.
  const Kinematics before = model.forward(position - kTimeStep * velocity);
  const Kinematics now = model.forward(position);
  const Kinematics after = model.forward(position + kTimeStep * velocity);
  double kinetic = 0;
  double potential = 0;
  for (size_t i = 0; i < model.stages.size(); ++i) {
    const Stage& stage = model.stages[i];
    const Vec3 com_velocity =
        (after.bodies[i + 1] * stage.com - before.bodies[i + 1] * stage.com) / (2 * kTimeStep);
    const Mat3 spin_matrix = now.bodies[i + 1].rotation.transpose() *
                             (after.bodies[i + 1].rotation - before.bodies[i + 1].rotation) /
                             (2 * kTimeStep);
    const Vec3 spin(spin_matrix(2, 1), spin_matrix(0, 2), spin_matrix(1, 0));
    kinetic += 0.5 * stage.mass * com_velocity.squaredNorm() + 0.5 * spin.dot(stage.inertia * spin);
    potential -= stage.mass * model.gravity.dot(now.bodies[i + 1] * stage.com);
  }

  for (int joint = 0; joint < model.numDofs(); ++joint) {
    if (const auto& motor = model.dofs[joint].motor) {
      kinetic +=
          0.5 * motor->count * motor->rotor_inertia * std::pow(motor->gearing * velocity[joint], 2);
    }
  }
  return {kinetic, potential};
}

}  // namespace

TEST(Model, FollowerStageMovesWithLeader) {
  const RobotModel model = example("elevator_arm.json");
  ASSERT_EQ(model.numDofs(), 3);

  VecX position(3);
  position << 0.5, 0, 0;
  const Kinematics kin = model.forward(position);
  EXPECT_NEAR(kin.bodies[1].translation.z(), 0.7, 1e-12);  // first stage: 0.2 + 0.5
  EXPECT_NEAR(kin.bodies[2].translation.z(), 1.3, 1e-12);  // carriage moves twice as far
}

TEST(Model, FinalizeRejectsBrokenModels) {
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<std::pair<const char*, std::function<void(RobotModel&)>>> mistakes = {
      {"origin", [](RobotModel& model) { model.stages[2].origin.translation.x() = kNan; }},
      {"origin", [](RobotModel& model) { model.stages[2].origin.rotation(0, 0) = kInf; }},
      {"ratio", [](RobotModel& model) { model.stages[1].ratio = kNan; }},
      {"offset", [](RobotModel& model) { model.stages[1].offset = kInf; }},
      {"mass", [](RobotModel& model) { model.stages[2].mass = kInf; }},
      {"centre of mass", [](RobotModel& model) { model.stages[2].com.y() = kNan; }},
      {"inertia", [](RobotModel& model) { model.stages[2].inertia(1, 1) = kNan; }},
      {"tube", [](RobotModel& model) { model.stages[2].shapes[0].pose.translation.x() = kNan; }},
      {"tube", [](RobotModel& model) { model.stages[2].shapes[0].radius = kInf; }},
      {"motor", [](RobotModel& model) { model.dofs[1].motor->torque_constant = kInf; }},
      {"rotor", [](RobotModel& model) { model.dofs[1].motor->rotor_inertia = kInf; }},
      {"pair", [](RobotModel& model) { model.pairs[0].body_b = 99; }},
      {"pair", [](RobotModel& model) { model.pairs[0].body_a = -1; }},
      {"pair", [](RobotModel& model) { model.pairs[0].shape_b = 99; }},
      {"velocity", [](RobotModel& model) { model.dofs[0].limits.velocity = 0; }},
      {"position", [](RobotModel& model) { model.dofs[0].limits.lower = 9; }},
      {"parent", [](RobotModel& model) { model.stages[1].parent = 3; }},
  };

  for (const auto& [fragment, make_mistake] : mistakes) {
    RobotModel model = example("elevator_arm.json");
    make_mistake(model);
    try {
      model.finalize();
      ADD_FAILURE() << "accepted a bad " << fragment;
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string(error.what()).find(fragment), std::string::npos) << error.what();
    }
  }
}

TEST(Model, StaticEffortSupportsGravity) {
  const RobotModel model = example("elevator_arm.json");
  const VecX position = VecX::Zero(3);
  const VecX zero = VecX::Zero(3);

  // At rest, effort must equal the gravity load.
  VecX effort;
  model.inverseDynamics(model.forward(position), zero, zero, effort);
  constexpr double kGravity = 9.81;

  // The carriage and all it carries move twice as far as the elevator joint, so count double.
  EXPECT_NEAR(effort[0], kGravity * (3.0 + 2 * (2.0 + 2.5 + 1.5)), 1e-9);
  EXPECT_NEAR(effort[1], kGravity * (2.5 * 0.25 + 1.5 * 0.65), 1e-9);
  EXPECT_NEAR(effort[2], kGravity * 1.5 * 0.10, 1e-9);
}

TEST(Model, ActuatorPowerEqualsRateOfEnergyChange) {
  RobotModel model = example("elevator_arm.json");
  model.dofs[1].motor->rotor_inertia = 1e-4;

  // A non-diagonal inertia and skew axis exercise every gyroscopic term.
  model.stages[3].axis = Vec3(0.3, -1, 0.5);
  model.stages[3].inertia << 0.03, 0.004, 0.002, 0.004, 0.02, 0.001, 0.002, 0.001, 0.04;
  model.finalize();

  for (int i = 0; i < 100; ++i) {
    const VecX position = randomConfig(model);
    const VecX velocity = randomVec(3, -3, 3);
    const VecX acceleration = randomVec(3, -20, 20);
    VecX effort;
    model.inverseDynamics(model.forward(position), velocity, acceleration, effort);

    // effort * velocity must equal the rate of change of total energy.
    constexpr double kTimeStep = 1e-4;
    auto total = [&](double time) {
      const auto [kinetic, potential] =
          energy(model, position + time * velocity + 0.5 * time * time * acceleration,
                 velocity + time * acceleration);
      return kinetic + potential;
    };
    const double power = (total(kTimeStep) - total(-kTimeStep)) / (2 * kTimeStep);
    EXPECT_NEAR(effort.dot(velocity), power, 1e-3 * (1 + std::abs(power)));
  }
}

TEST(Model, DistanceGradientMatchesFiniteDifference) {
  for (const char* file : {"elevator_arm.json", "six_axis.json"}) {
    const RobotModel model = example(file);
    int checked = 0;
    int bad = 0;
    for (int i = 0; i < 400; ++i) {
      const VecX position = randomConfig(model);
      const Kinematics kin = model.forward(position);
      for (int pair = 0; pair < static_cast<int>(model.pairs.size()); ++pair) {
        const Distance distance = model.pairDistance(pair, kin);
        VecX gradient = VecX::Zero(model.numDofs());
        VecX finite_difference = gradient;
        model.addDistanceGradient(pair, kin, distance, 1.0, gradient);

        for (int j = 0; j < model.numDofs(); ++j) {
          VecX below = position;
          VecX above = position;
          below[j] -= 1e-6;
          above[j] += 1e-6;
          finite_difference[j] = (model.pairDistance(pair, model.forward(above)).value -
                                  model.pairDistance(pair, model.forward(below)).value) /
                                 2e-6;
        }
        ++checked;
        bad += (gradient - finite_difference).norm() > 1e-3;
      }
    }

    // Distance has kinks (e.g. switching contact face); they must be rare.
    EXPECT_LT(bad, checked / 200) << file << ": " << bad << " of " << checked;
  }
}

TEST(Model, PairRateBoundsDistanceChange) {
  for (const char* file : {"elevator_arm.json", "six_axis.json"}) {
    const RobotModel model = example(file);
    for (int i = 0; i < 2000; ++i) {
      const VecX first = randomConfig(model);
      const VecX second = first + 0.05 * (randomConfig(model) - first);
      const Kinematics first_kin = model.forward(first);
      const Kinematics second_kin = model.forward(second);

      // No pair may change by more than its rate allows.
      for (int pair = 0; pair < static_cast<int>(model.pairs.size()); ++pair) {
        const double change = std::abs(model.pairDistance(pair, second_kin).value -
                                       model.pairDistance(pair, first_kin).value);
        ASSERT_LE(change, model.pairRate(pair).dot((second - first).cwiseAbs()) + 1e-7)
            << model.pairName(pair);
      }
    }
  }
}
