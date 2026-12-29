#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <stdexcept>
#include <thread>

#include "swoop/config.hpp"
#include "test_robots.hpp"

using namespace swoop;

namespace {

Config example(const std::string& file) {
  return loadConfigFile(std::string(ROBOTS_DIR) + "/" + file);
}

VecX freeConfig(const RobotModel& model, std::mt19937& rng) {
  std::uniform_real_distribution<double> uniform(0, 1);
  while (true) {
    VecX pose(model.numDofs());
    for (int joint = 0; joint < model.numDofs(); ++joint) {
      pose[joint] =
          model.dofs[joint].limits.lower +
          uniform(rng) * (model.dofs[joint].limits.upper - model.dofs[joint].limits.lower);
    }
    if (model.contacts(pose).empty()) {
      return pose;
    }
  }
}

// Dense check that shares no code with the planner's validator beyond the model.
void expectSafe(const RobotModel& model, const Trajectory& trajectory) {
  constexpr int kSteps = 1500;
  const double time_step = trajectory.duration() / kSteps;
  VecX effort;
  VecX last_acceleration = trajectory.sample(0).acceleration;
  for (int i = 0; i <= kSteps; ++i) {
    const State state = trajectory.sample(trajectory.duration() * i / kSteps);
    const VecX jerk = (state.acceleration - last_acceleration) / time_step;
    last_acceleration = state.acceleration;
    const Kinematics kin = model.forward(state.position);
    model.inverseDynamics(kin, state.velocity, state.acceleration, effort);
    for (int pair = 0; pair < static_cast<int>(model.pairs.size()); ++pair) {
      ASSERT_GT(model.pairDistance(pair, kin).value, model.pairs[pair].margin - 2e-4)
          << model.pairName(pair);
    }
    for (int joint = 0; joint < model.numDofs(); ++joint) {
      const Limits& limits = model.dofs[joint].limits;
      ASSERT_GT(state.position[joint], limits.lower - 1e-5);
      ASSERT_LT(state.position[joint], limits.upper + 1e-5);
      ASSERT_LT(std::abs(state.velocity[joint]), limits.velocity * 1.002);
      ASSERT_LT(std::abs(state.acceleration[joint]), limits.acceleration * 1.002);
      ASSERT_LT(std::abs(jerk[joint]), limits.jerk * 1.002);
      if (const auto& motor = model.dofs[joint].motor) {
        const double amps = effort[joint] / (motor->count * motor->torque_constant *
                                             motor->gearing * motor->efficiency);
        const double volts = amps * motor->resistance +
                             state.velocity[joint] * motor->gearing / motor->velocity_constant;
        ASSERT_LT(std::abs(amps), motor->max_stator_current * 1.01);
        ASSERT_LT(std::abs(volts), motor->max_voltage * 1.01);
        ASSERT_LT(amps * volts / motor->bus_voltage, motor->max_supply_current * 1.01);
      }
    }
  }
}

// Largest velocity or acceleration of any joint, relative to the limit scaled by `scale`.
double peakOverScale(const RobotModel& model, const Trajectory& trajectory, double scale) {
  constexpr int kSteps = 1000;
  double peak = 0;
  for (int i = 0; i <= kSteps; ++i) {
    const State state = trajectory.sample(trajectory.duration() * i / kSteps);
    for (int joint = 0; joint < model.numDofs(); ++joint) {
      const Limits& limits = model.dofs[joint].limits;
      peak = std::max(peak, std::abs(state.velocity[joint]) / (scale * limits.velocity));
      peak = std::max(peak, std::abs(state.acceleration[joint]) / (scale * limits.acceleration));
    }
  }
  return peak;
}

// Two-link planar arm that has to bend around a post to get from one side to the other.
Config armAndPost() {
  return parseConfig(R"({"gravity":[0,0,0],
    "obstacles":[{"name":"post","type":"capsule","from":[0.8,0,-1],"to":[0.8,0,1],"radius":0.05}],
    "collision":{"ignore":[["a","b"]]},
    "stages":[
     {"name":"a","type":"rotational","axis":[0,0,1],"limits":{"position":[-3,3],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0,0,0],"to":[0.5,0,0],"radius":0.03}]},
     {"name":"b","type":"rotational","axis":[0,0,1],"origin":{"xyz":[0.5,0,0]},
      "limits":{"position":[-2.8,2.8],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0,0,0],"to":[0.5,0,0],"radius":0.03}]}]})");
}

}  // namespace

TEST(Planner, NearTimeOptimalForSingleJoint) {
  const Planner planner = singleJoint();
  const PlanResult result = planner.plan({.start_position = vec({0}), .goal_position = vec({3})});
  ASSERT_TRUE(result.ok()) << result.message;

  // Duration must be within 8% of the time-optimal profile, and not below it.
  const double optimal = 3.0 / 2 + 2.0 / 4;  // trapezoidal profile
  EXPECT_GT(result.trajectory.duration(), optimal);
  EXPECT_LT(result.trajectory.duration(), optimal * 1.08);

  EXPECT_NEAR(result.trajectory.sample(0).position[0], 0, 1e-9);
  EXPECT_NEAR(result.trajectory.sample(1e9).position[0], 3, 1e-9);
  EXPECT_NEAR(result.trajectory.sample(1e9).velocity[0], 0, 1e-9);
}

TEST(Planner, HonoursBoundaryStates) {
  const Planner planner = singleJoint();
  const PlanResult result = planner.plan({.start_position = vec({0}),
                                          .start_velocity = vec({-1.5}),
                                          .start_acceleration = vec({1.0}),
                                          .goal_position = vec({1}),
                                          .goal_velocity = vec({0.5})});
  ASSERT_TRUE(result.ok()) << result.message;

  const State start = result.trajectory.sample(0),
              finish = result.trajectory.sample(result.trajectory.duration());
  EXPECT_NEAR(start.position[0], 0, 1e-9);
  EXPECT_NEAR(start.velocity[0], -1.5, 1e-9);
  EXPECT_NEAR(start.acceleration[0], 1.0, 1e-9);
  EXPECT_NEAR(finish.position[0], 1, 1e-9);
  EXPECT_NEAR(finish.velocity[0], 0.5, 1e-9);
}

TEST(Planner, VelocityScaleSlowsTheMove) {
  const Planner planner = singleJoint();
  const PlanResult result =
      planner.plan({.start_position = vec({0}), .goal_position = vec({3}), .velocity_scale = 0.25});
  ASSERT_TRUE(result.ok()) << result.message;
  EXPECT_LT(result.validation.velocity[0], 0.2501);
}

TEST(Planner, ScalesHoldWhenTheOptimizerIsCutShort) {
  for (const char* file : {"elevator_arm.json", "six_axis.json"}) {
    Config config = example(file);
    config.options.max_time = 10;
    config.options.max_iterations = 3;
    const Planner planner(config.model, config.options);

    std::mt19937 rng(9);
    int solved = 0;
    for (int i = 0; i < 20; ++i) {
      constexpr double kScale = 0.5;
      const PlanResult result = planner.plan({.start_position = freeConfig(config.model, rng),
                                              .goal_position = freeConfig(config.model, rng),
                                              .velocity_scale = kScale,
                                              .acceleration_scale = kScale});
      if (!result.ok()) {
        continue;
      }
      ++solved;
      EXPECT_LT(peakOverScale(config.model, result.trajectory, kScale), 1.002) << file << " " << i;

      // The result is still reported against the model's own limits.
      EXPECT_TRUE(result.validation.ok());
      EXPECT_LT(result.validation.velocity.maxCoeff(), kScale * 1.002);
    }
    EXPECT_GT(solved, 5) << file;
  }
}

TEST(Planner, SlowingDownMidMoveStillFindsAPlan) {
  // At 1.5 m/s and speeding up, the joint cannot stay under the scaled limit of 0.4 m/s.
  const Planner planner = singleJoint();
  const PlanResult result = planner.plan({.start_position = vec({0}),
                                          .start_velocity = vec({1.5}),
                                          .start_acceleration = vec({3}),
                                          .goal_position = vec({3}),
                                          .velocity_scale = 0.2});
  ASSERT_TRUE(result.ok()) << result.message;
  expectSafe(planner.model(), result.trajectory);
}

TEST(Planner, GivesUpWhenOutOfTime) {
  const Planner planner(armAndPost().model, {.max_time = 1e-6});
  const PlanResult result =
      planner.plan({.start_position = vec({-0.8, 0}), .goal_position = vec({0.8, 0})});
  EXPECT_EQ(result.status, PlanStatus::Timeout);
  EXPECT_NE(result.message.find("ran out of time"), std::string::npos) << result.message;
  EXPECT_TRUE(result.trajectory.empty());
}

TEST(Planner, RejectsMaxTimeItCannotMeasure) {
  const RobotModel model = singleJoint().model();
  for (const double max_time : {0.0, -1.0, 3601.0, 1e10, kInf, std::nan("")}) {
    EXPECT_THROW(Planner(model, {.max_time = max_time}), std::invalid_argument) << max_time;
  }
  EXPECT_NO_THROW(Planner(model, {.max_time = 3600}));
}

TEST(Planner, SurvivesCostsTooLargeToOptimize) {
  // The linear system overflows, so no step can be solved for. The seed itself is valid.
  const Planner planner(singleJoint().model(), {.max_time = 5, .smoothness = 1e308});
  const PlanResult result = planner.plan({.start_position = vec({0}), .goal_position = vec({3})});
  if (result.ok()) {
    expectSafe(planner.model(), result.trajectory);
  }
}

TEST(Planner, OneInstanceServesManyThreads) {
  Config config = example("elevator_arm.json");
  config.options.max_time = 60;
  const Planner planner(config.model, config.options);
  const PlanRequest request{.start_position = vec({0.3, 1.0, 0}),
                            .goal_position = vec({0.6, 1.2, -0.8})};
  const PlanResult expected = planner.plan(request);
  ASSERT_TRUE(expected.ok()) << expected.message;

  std::vector<PlanResult> results(4);
  std::vector<std::thread> threads;
  for (PlanResult& result : results) {
    threads.emplace_back([&planner, &request, &result] { result = planner.plan(request); });
  }
  for (std::thread& thread : threads) {
    thread.join();
  }
  for (const PlanResult& result : results) {
    EXPECT_EQ(result.trajectory.controlPoints(), expected.trajectory.controlPoints());
  }
}

TEST(Planner, RejectsBadRequests) {
  const Config config = example("elevator_arm.json");
  const Planner planner(config.model, config.options);

  const VecX clear = vec({0.3, 1.0, 0});
  EXPECT_EQ(planner.plan({.start_position = vec({0}), .goal_position = clear}).status,
            PlanStatus::InvalidRequest);
  EXPECT_EQ(planner.plan({.start_position = clear, .goal_position = vec({9, 0, 0})}).status,
            PlanStatus::InvalidRequest);

  // Arm pointing straight down into the chassis.
  const VecX hit = vec({0, -1.4, 0});
  EXPECT_EQ(planner.plan({.start_position = clear, .goal_position = hit}).status,
            PlanStatus::GoalInCollision);
  EXPECT_EQ(planner.plan({.start_position = hit, .goal_position = clear}).status,
            PlanStatus::StartInCollision);
}

TEST(Planner, AlreadyAtGoal) {
  const PlanResult result =
      singleJoint().plan({.start_position = vec({1}), .goal_position = vec({1})});
  ASSERT_TRUE(result.ok());
  EXPECT_EQ(result.trajectory.duration(), 0);
  EXPECT_NEAR(result.trajectory.sample(0).position[0], 1, 1e-12);
}

TEST(Planner, AlreadyAtGoalStillChecksTheMotors) {
  // A 1 A stator limit: the shoulder cannot hold the arm, even without moving.
  Config config = example("elevator_arm.json");
  config.model.dofs[1].motor->max_stator_current = 1;
  const VecX pose = vec({0.3, 1.0, 0});
  const PlanResult result =
      Planner(config.model, config.options).plan({.start_position = pose, .goal_position = pose});
  EXPECT_EQ(result.status, PlanStatus::NoSolution);
  EXPECT_TRUE(result.trajectory.empty());
  EXPECT_NE(result.message.find("too weak to hold"), std::string::npos) << result.message;
}

TEST(Planner, MinDistanceIsExact) {
  // Far from the wall, the collision check itself only needs a rough lower bound.
  const Planner planner(ballAndWall(), {.max_time = 10});
  const PlanResult result = planner.plan({.start_position = vec({1}), .goal_position = vec({2})});
  ASSERT_TRUE(result.ok()) << result.message;

  // Nearest at the start: 1 m, less the ball's radius and half the wall.
  EXPECT_NEAR(result.validation.min_distance, 1 - 0.01 - 0.0005, 1e-9);
  EXPECT_EQ(result.validation.closest_pair, 0);
}

TEST(Planner, GoesAroundAnObstacle) {
  const Config config = armAndPost();
  Planner planner(config.model, {.max_time = 5});
  const PlanResult result =
      planner.plan({.start_position = vec({-0.8, 0}), .goal_position = vec({0.8, 0})});
  ASSERT_TRUE(result.ok()) << result.message;
  expectSafe(config.model, result.trajectory);
}

class RandomMoves : public testing::TestWithParam<const char*> {};

TEST_P(RandomMoves, AreSafe) {
  Config config = example(GetParam());
  config.options.max_time = 10;  // independent of test machine load
  const Planner planner(config.model, config.options);
  std::mt19937 rng(11);
  int solved = 0;
  constexpr int kCount = 100;
  for (int i = 0; i < kCount; ++i) {
    // The elevator arm cannot swing past its own top bar without folding the
    // gripper into the arm, so only moves on the front side are always possible.
    auto pick = [&] {
      VecX pose = freeConfig(config.model, rng);
      while (config.model.numDofs() == 3 && pose[1] > 1.4) {
        pose = freeConfig(config.model, rng);
      }
      return pose;
    };

    const VecX start = pick();
    const VecX goal = pick();
    const PlanResult result = planner.plan({.start_position = start, .goal_position = goal});
    if (!result.ok()) {
      continue;
    }
    ++solved;
    expectSafe(config.model, result.trajectory);
    if (HasFatalFailure()) {
      FAIL() << "case " << i;
    }
  }
  EXPECT_GE(solved, kCount * 95 / 100);
}

INSTANTIATE_TEST_SUITE_P(Robots, RandomMoves,
                         testing::Values("elevator_arm.json", "six_axis.json"));

// Each instance runs a third of the same 60 cases, so that they can run side by side.
class Replans : public testing::TestWithParam<int> {};

TEST_P(Replans, FromMidTrajectory) {
  Config config = example("elevator_arm.json");
  config.options.max_time = 10;
  const Planner planner(config.model, config.options);
  std::mt19937 rng(5);
  int solved = 0;
  int solved_without_acceleration = 0;
  int tried = 0;
  for (int i = 0; i < 60; ++i) {
    const VecX start = freeConfig(config.model, rng);
    const VecX goal = freeConfig(config.model, rng);
    if (i % 3 != GetParam()) {
      continue;
    }

    // Plan a move, and take the state 40% of the way through.
    const PlanResult first = planner.plan({.start_position = start, .goal_position = goal});
    if (!first.ok()) {
      continue;
    }
    const State state = first.trajectory.sample(0.4 * first.trajectory.duration());

    // Same goal: a feasible continuation is known to exist.
    ++tried;
    const PlanResult result =
        planner.plan({.start_position = state.position,
                      .start_velocity = state.velocity,
                      .start_acceleration = state.acceleration,
                      .goal_position = first.trajectory.sample(1e9).position});
    solved += result.ok();

    // Encoders give velocity but rarely a usable acceleration.
    const PlanResult encoder_result =
        planner.plan({.start_position = state.position,
                      .start_velocity = state.velocity,
                      .goal_position = first.trajectory.sample(1e9).position});
    if (!encoder_result.ok()) {
      continue;
    }
    ++solved_without_acceleration;
    EXPECT_LT((encoder_result.trajectory.sample(0).velocity - state.velocity).norm(), 1e-9);
    expectSafe(config.model, encoder_result.trajectory);
  }
  EXPECT_GE(solved_without_acceleration, tried * 95 / 100)
      << solved_without_acceleration << " of " << tried;
  EXPECT_GE(solved, tried * 95 / 100) << solved << " of " << tried;
}

INSTANTIATE_TEST_SUITE_P(Thirds, Replans, testing::Values(0, 1, 2));

TEST(Planner, SameRequestGivesSamePlan) {
  Config config = example("six_axis.json");
  config.options.max_time = 10;
  const Planner planner(config.model, config.options);
  std::mt19937 rng(2);
  const PlanRequest req{.start_position = freeConfig(config.model, rng),
                        .goal_position = freeConfig(config.model, rng)};
  EXPECT_EQ(planner.plan(req).trajectory.controlPoints(),
            planner.plan(req).trajectory.controlPoints());
}

TEST(Planner, FailuresNameTheRealCause) {
  // message() plans a move that must fail and returns the reason. expect() checks its words.
  const VecX start = vec({0.3, 1.0, 0});
  const VecX goal = vec({0.6, 1.2, -0.8});
  auto message = [](Config config, const PlanRequest& request) {
    config.options.max_time = 60;
    const PlanResult out = Planner(config.model, config.options).plan(request);
    EXPECT_EQ(out.status, PlanStatus::NoSolution) << out.message;
    EXPECT_TRUE(out.trajectory.empty());
    return out.message;
  };
  auto expect = [](const std::string& text, std::initializer_list<const char*> parts) {
    for (const char* part : parts) {
      EXPECT_NE(text.find(part), std::string::npos) << text;
    }
  };
  const Config arm = example("elevator_arm.json");

  // 1 A stator limit: the shoulder cannot hold the arm.
  Config weak = arm;
  weak.model.dofs[1].motor->max_stator_current = 1;
  expect(message(weak, {.start_position = start, .goal_position = goal}),
         {"shoulder is too weak to hold", "stator current"});

  // Start too fast to stop before the end of travel, then before a collision.
  expect(message(arm, {.start_position = vec({0.68, 1, 0}),
                       .start_velocity = vec({1.9, 0, 0}),
                       .goal_position = goal}),
         {"elevator is moving too fast", "range"});
  expect(message(arm, {.start_position = vec({0, -0.2, 0}),
                       .start_velocity = vec({0, -5.9, 0}),
                       .goal_position = goal}),
         {"moving too fast", "braking as hard"});

  // A post between start and goal that a single joint cannot get around.
  const Config post = parseConfig(R"({"gravity":[0,0,0],
    "obstacles":[{"name":"post","type":"capsule","from":[0.4,0,-1],"to":[0.4,0,1],"radius":0.05}],
    "stages":[{"name":"a","type":"rotational","axis":[0,0,1],"limits":{"position":[-2,2],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0,0,0],"to":[0.5,0,0],"radius":0.03}]}]})");
  expect(message(post, {.start_position = vec({-1}), .goal_position = vec({1})}),
         {"no collision-free path", "world/post and a/l"});
}

TEST(Planner, JoinedStagesCannotFoldIntoEachOther) {
  const Config config = parseConfig(R"({"gravity":[0,0,0],"stages":[
     {"name":"a","type":"rotational","axis":[0,0,1],"limits":{"position":[-3,3],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0,0,0],"to":[0.4,0,0],"radius":0.03}]},
     {"name":"b","type":"rotational","axis":[0,0,1],"origin":{"xyz":[0.5,0,0]},
      "limits":{"position":[-3.1,3.1],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0.1,0,0],"to":[0.5,0,0],"radius":0.03}]}]})");

  const PlanResult result =
      Planner(config.model).plan({.start_position = vec({0, 0}), .goal_position = vec({0, 3.1})});
  EXPECT_EQ(result.status, PlanStatus::GoalInCollision);
  EXPECT_NE(result.message.find("a/l and b/l"), std::string::npos) << result.message;
}
