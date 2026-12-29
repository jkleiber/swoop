#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "test_robots.hpp"

using namespace swoop;

namespace {

// Control points for one joint.
MatX controlPoints(std::initializer_list<double> values) { return vec(values).transpose(); }

}  // namespace

TEST(Validate, RejectsUnusableTimes) {
  const Planner planner(ballAndWall());
  const MatX moving = controlPoints({1, 1, 1, 1, 1.1, 1.1, 1.1, 1.1});
  EXPECT_TRUE(planner.validate(Trajectory(moving, 0.1)).ok());
  for (const double segment_time : {0.0, -0.1, kInf, std::nan("")}) {
    const Validation validation = planner.validate(Trajectory(moving, segment_time));
    EXPECT_FALSE(validation.ok()) << segment_time;
    EXPECT_FALSE(validation.message.empty()) << segment_time;
  }

  // A plan that is already at the goal takes no time.
  EXPECT_TRUE(planner.validate(Trajectory(MatX::Constant(1, 8, 1.0), 0)).ok());
  EXPECT_FALSE(planner.validate(Trajectory()).ok());

  // Each segment is finite here, but the whole motion is not.
  EXPECT_FALSE(planner.validate(Trajectory(moving, 1.7e308)).ok());
}

TEST(Validate, NamesTheLimitThatIsBroken) {
  const Planner planner = singleJoint();
  const MatX moving = controlPoints({0, 0, 0, 0, 1, 1, 1, 1});
  EXPECT_TRUE(planner.validate(Trajectory(moving, 1)).ok());
  EXPECT_NE(planner.validate(Trajectory(moving, 0.45)).message.find("acceleration"),
            std::string::npos);
  EXPECT_NE(planner.validate(Trajectory(moving, 0.1)).message.find("velocity"), std::string::npos);
  EXPECT_NE(planner.validate(Trajectory(6 * moving, 9)).message.find("position range"),
            std::string::npos);

  // Far outside the range: this must neither pass nor take forever.
  EXPECT_FALSE(Planner(ballAndWall()).validate(Trajectory(1e15 * moving, 1)).ok());
}

TEST(Validate, CannotStepOverAThinWall) {
  const RobotModel model = ballAndWall();
  const Trajectory trajectory(controlPoints({-1, -1, -1, -1, 1, 1, 1, 1}), 0.1);

  // At the knots, the ball is nowhere near the wall.
  for (int i = 0; i <= trajectory.segments(); ++i) {
    const Kinematics kin = model.forward(trajectory.sample(i * trajectory.segmentTime()).position);
    ASSERT_GT(model.pairDistance(0, kin).value, 0.3);
  }

  const Validation validation = Planner(model).validate(trajectory);
  EXPECT_TRUE(validation.within_limits) << validation.message;
  EXPECT_FALSE(validation.collision_free);
  EXPECT_LT(validation.min_distance, 0);
}

TEST(Trajectory, DerivativesMatchFiniteDifferences) {
  std::mt19937 rng(4);
  std::uniform_real_distribution<double> uniform(-1, 1);
  const MatX points = MatX::NullaryExpr(2, 9, [&](auto, auto) { return uniform(rng); });
  const Trajectory trajectory(points, 0.2);

  constexpr double kTimeStep = 1e-5;
  for (double time = 0.01; time < trajectory.duration() - 0.01; time += 0.013) {
    const State before = trajectory.sample(time - kTimeStep);
    const State now = trajectory.sample(time);
    const State after = trajectory.sample(time + kTimeStep);
    const VecX velocity = (after.position - before.position) / (2 * kTimeStep);
    const VecX acceleration = (after.velocity - before.velocity) / (2 * kTimeStep);
    EXPECT_LT((now.velocity - velocity).norm(), 1e-6) << time;
    EXPECT_LT((now.acceleration - acceleration).norm(), 1e-2) << time;
  }
}
