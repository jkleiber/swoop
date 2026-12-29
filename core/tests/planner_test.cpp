#include <gtest/gtest.h>

#include <random>

#include "trajopt/config.hpp"

using namespace trajopt;

namespace {

Config example(const std::string& file) { return loadConfigFile(std::string(ROBOTS_DIR) + "/" + file); }

VecX vec(std::initializer_list<double> v) {
  return Eigen::Map<const VecX>(v.begin(), static_cast<long>(v.size()));
}

Planner singleJoint() {
  return Planner(parseConfig(R"({"stages":[{"name":"j","type":"linear","axis":[1,0,0],
    "limits":{"position":[-5,5],"velocity":2,"acceleration":4}}]})")
                     .model);
}

VecX freeConfig(const RobotModel& m, std::mt19937& rng) {
  std::uniform_real_distribution<double> u(0, 1);
  while (true) {
    VecX q(m.numDofs());
    for (int d = 0; d < m.numDofs(); ++d) {
      q[d] = m.dofs[d].limits.lower + u(rng) * (m.dofs[d].limits.upper - m.dofs[d].limits.lower);
    }
    if (m.contacts(q).empty()) {
      return q;
    }
  }
}

// Dense check that shares no code with the planner's validator beyond the model.
void expectSafe(const RobotModel& m, const Trajectory& t) {
  constexpr int kSteps = 1500;
  VecX effort;
  for (int i = 0; i <= kSteps; ++i) {
    const State s = t.sample(t.duration() * i / kSteps);
    const Kinematics k = m.forward(s.position);
    m.inverseDynamics(k, s.velocity, s.acceleration, effort);
    for (int p = 0; p < static_cast<int>(m.pairs.size()); ++p) {
      ASSERT_GT(m.pairDistance(p, k).value, m.pairs[p].margin - 2e-4) << m.pairName(p);
    }
    for (int d = 0; d < m.numDofs(); ++d) {
      const Limits& l = m.dofs[d].limits;
      ASSERT_GT(s.position[d], l.lower - 1e-5);
      ASSERT_LT(s.position[d], l.upper + 1e-5);
      ASSERT_LT(std::abs(s.velocity[d]), l.velocity * 1.002);
      ASSERT_LT(std::abs(s.acceleration[d]), l.acceleration * 1.002);
      if (const auto& mo = m.dofs[d].motor) {
        const double amps = effort[d] / (mo->count * mo->kt * mo->gearing * mo->efficiency);
        const double volts = amps * mo->resistance + s.velocity[d] * mo->gearing / mo->kv;
        ASSERT_LT(std::abs(amps), mo->max_stator_current * 1.01);
        ASSERT_LT(std::abs(volts), mo->max_voltage * 1.01);
        ASSERT_LT(amps * volts / mo->bus_voltage, mo->max_supply_current * 1.01);
      }
    }
  }
}

}  // namespace

TEST(Planner, NearTimeOptimalForSingleJoint) {
  const Planner p = singleJoint();
  const PlanResult r = p.plan({.start_position = vec({0}), .goal_position = vec({3})});
  ASSERT_TRUE(r.ok()) << r.message;

  // Duration must be within 8% of the time-optimal profile, and not below it.
  const double optimal = 3.0 / 2 + 2.0 / 4;  // trapezoidal profile
  EXPECT_GT(r.trajectory.duration(), optimal);
  EXPECT_LT(r.trajectory.duration(), optimal * 1.08);

  EXPECT_NEAR(r.trajectory.sample(0).position[0], 0, 1e-9);
  EXPECT_NEAR(r.trajectory.sample(1e9).position[0], 3, 1e-9);
  EXPECT_NEAR(r.trajectory.sample(1e9).velocity[0], 0, 1e-9);
}

TEST(Planner, HonoursBoundaryStates) {
  const Planner p = singleJoint();
  const PlanResult r = p.plan({.start_position = vec({0}), .start_velocity = vec({-1.5}), .start_acceleration = vec({1.0}), .goal_position = vec({1}), .goal_velocity = vec({0.5})});
  ASSERT_TRUE(r.ok()) << r.message;

  const State a = r.trajectory.sample(0), b = r.trajectory.sample(r.trajectory.duration());
  EXPECT_NEAR(a.position[0], 0, 1e-9);
  EXPECT_NEAR(a.velocity[0], -1.5, 1e-9);
  EXPECT_NEAR(a.acceleration[0], 1.0, 1e-9);
  EXPECT_NEAR(b.position[0], 1, 1e-9);
  EXPECT_NEAR(b.velocity[0], 0.5, 1e-9);
}

TEST(Planner, VelocityScaleSlowsTheMove) {
  const Planner p = singleJoint();
  const PlanResult r = p.plan({.start_position = vec({0}), .goal_position = vec({3}), .velocity_scale = 0.25});
  ASSERT_TRUE(r.ok()) << r.message;
  EXPECT_LT(r.validation.velocity[0], 0.2501);
}

TEST(Planner, RejectsBadRequests) {
  const Config c = example("elevator_arm.json");
  const Planner p(c.model, c.options);

  const VecX ok = vec({0.3, 1.0, 0});
  EXPECT_EQ(p.plan({.start_position = vec({0}), .goal_position = ok}).status, PlanStatus::InvalidRequest);
  EXPECT_EQ(p.plan({.start_position = ok, .goal_position = vec({9, 0, 0})}).status, PlanStatus::InvalidRequest);

  // Arm pointing straight down into the chassis.
  const VecX hit = vec({0, -1.4, 0});
  EXPECT_EQ(p.plan({.start_position = ok, .goal_position = hit}).status, PlanStatus::GoalInCollision);
  EXPECT_EQ(p.plan({.start_position = hit, .goal_position = ok}).status, PlanStatus::StartInCollision);
}

TEST(Planner, AlreadyAtGoal) {
  const PlanResult r = singleJoint().plan({.start_position = vec({1}), .goal_position = vec({1})});
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.trajectory.duration(), 0);
  EXPECT_NEAR(r.trajectory.sample(0).position[0], 1, 1e-12);
}

TEST(Planner, GoesAroundAnObstacle) {
  // Planar two-link arm with a post on the direct path.
  const Config c = parseConfig(R"({"gravity":[0,0,0],
    "obstacles":[{"name":"post","type":"capsule","from":[0.8,0,-1],"to":[0.8,0,1],"radius":0.05}],
    "collision":{"ignore":[["a","b"]]},
    "stages":[
     {"name":"a","type":"rotational","axis":[0,0,1],"limits":{"position":[-3,3],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0,0,0],"to":[0.5,0,0],"radius":0.03}]},
     {"name":"b","type":"rotational","axis":[0,0,1],"origin":{"xyz":[0.5,0,0]},
      "limits":{"position":[-2.8,2.8],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0,0,0],"to":[0.5,0,0],"radius":0.03}]}]})");

  Planner p(c.model, {.max_time = 5});
  const PlanResult r = p.plan({.start_position = vec({-0.8, 0}), .goal_position = vec({0.8, 0})});
  ASSERT_TRUE(r.ok()) << r.message;
  expectSafe(c.model, r.trajectory);
}

TEST(Planner, RandomMovesAreSafe) {
  for (const char* file : {"elevator_arm.json", "six_axis.json"}) {
    Config c = example(file);
    c.options.max_time = 10;  // independent of test machine load
    const Planner p(c.model, c.options);
    std::mt19937 rng(11);
    int solved = 0;
    constexpr int kCount = 100;
    for (int i = 0; i < kCount; ++i) {
      // The elevator arm cannot swing past its own top bar without folding the
      // gripper into the arm, so only moves on the front side are always possible.
      auto pick = [&] {
        VecX q = freeConfig(c.model, rng);
        while (c.model.numDofs() == 3 && q[1] > 1.4) {
          q = freeConfig(c.model, rng);
        }
        return q;
      };

      const VecX a = pick();
      const VecX b = pick();
      const PlanResult r = p.plan({.start_position = a, .goal_position = b});
      if (!r.ok()) {
        continue;
      }
      ++solved;
      expectSafe(c.model, r.trajectory);
      if (HasFatalFailure()) {
        FAIL() << file << " case " << i;
      }
    }
    EXPECT_GE(solved, kCount * 95 / 100) << file;
  }
}

TEST(Planner, ReplansFromMidTrajectory) {
  Config c = example("elevator_arm.json");
  c.options.max_time = 10;
  const Planner p(c.model, c.options);
  std::mt19937 rng(5);
  int solved = 0;
  int solved_without_acceleration = 0;
  int tried = 0;
  for (int i = 0; i < 60; ++i) {
    // Plan a move, and take the state 40% of the way through.
    const PlanResult first = p.plan({.start_position = freeConfig(c.model, rng), .goal_position = freeConfig(c.model, rng)});
    if (!first.ok()) {
      continue;
    }
    const State s = first.trajectory.sample(0.4 * first.trajectory.duration());

    // Same goal: a feasible continuation is known to exist.
    ++tried;
    const PlanResult r = p.plan({.start_position = s.position, .start_velocity = s.velocity, .start_acceleration = s.acceleration, .goal_position = first.trajectory.sample(1e9).position});
    solved += r.ok();

    // Encoders give velocity but rarely a usable acceleration.
    const PlanResult v = p.plan({.start_position = s.position, .start_velocity = s.velocity, .goal_position = first.trajectory.sample(1e9).position});
    if (!v.ok()) {
      continue;
    }
    ++solved_without_acceleration;
    EXPECT_LT((v.trajectory.sample(0).velocity - s.velocity).norm(), 1e-9);
    expectSafe(c.model, v.trajectory);
  }
  EXPECT_GE(solved_without_acceleration, tried * 95 / 100) << solved_without_acceleration << " of " << tried;
  EXPECT_GE(solved, tried * 95 / 100) << solved << " of " << tried;
}

TEST(Planner, SameRequestGivesSamePlan) {
  Config c = example("six_axis.json");
  c.options.max_time = 10;
  const Planner p(c.model, c.options);
  std::mt19937 rng(2);
  const PlanRequest req{.start_position = freeConfig(c.model, rng), .goal_position = freeConfig(c.model, rng)};
  EXPECT_EQ(p.plan(req).trajectory.controlPoints(), p.plan(req).trajectory.controlPoints());
}

TEST(Planner, FailuresNameTheRealCause) {
  // message() plans a move that must fail and returns the reason. expect() checks its words.
  const VecX a = vec({0.3, 1.0, 0});
  const VecX g = vec({0.6, 1.2, -0.8});
  auto message = [](Config c, const PlanRequest& r) {
    c.options.max_time = 5;
    const PlanResult out = Planner(c.model, c.options).plan(r);
    EXPECT_EQ(out.status, PlanStatus::NoSolution) << out.message;
    EXPECT_TRUE(out.trajectory.empty());
    return out.message;
  };
  auto expect = [](const std::string& text, std::initializer_list<const char*> parts) {
    for (const char* p : parts) {
      EXPECT_NE(text.find(p), std::string::npos) << text;
    }
  };
  const Config arm = example("elevator_arm.json");

  // 1 A stator limit: the shoulder cannot hold the arm.
  Config weak = arm;
  weak.model.dofs[1].motor->max_stator_current = 1;
  expect(message(weak, {.start_position = a, .goal_position = g}), {"shoulder is too weak to hold", "stator current"});

  // Start too fast to stop before the end of travel, then before a collision.
  expect(message(arm, {.start_position = vec({0.68, 1, 0}), .start_velocity = vec({1.9, 0, 0}), .goal_position = g}),
         {"elevator is moving too fast", "range"});
  expect(message(arm, {.start_position = vec({0, -0.2, 0}), .start_velocity = vec({0, -5.9, 0}), .goal_position = g}),
         {"moving too fast", "full braking"});

  // A post between start and goal that a single joint cannot get around.
  const Config post = parseConfig(R"({"gravity":[0,0,0],
    "obstacles":[{"name":"post","type":"capsule","from":[0.4,0,-1],"to":[0.4,0,1],"radius":0.05}],
    "stages":[{"name":"a","type":"rotational","axis":[0,0,1],"limits":{"position":[-2,2],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0,0,0],"to":[0.5,0,0],"radius":0.03}]}]})");
  expect(message(post, {.start_position = vec({-1}), .goal_position = vec({1})}),
         {"no collision-free path", "world/post and a/l"});
}

TEST(Planner, JoinedStagesCannotFoldIntoEachOther) {
  const Config c = parseConfig(R"({"gravity":[0,0,0],"stages":[
     {"name":"a","type":"rotational","axis":[0,0,1],"limits":{"position":[-3,3],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0,0,0],"to":[0.4,0,0],"radius":0.03}]},
     {"name":"b","type":"rotational","axis":[0,0,1],"origin":{"xyz":[0.5,0,0]},
      "limits":{"position":[-3.1,3.1],"velocity":3,"acceleration":15},
      "collision":[{"name":"l","type":"capsule","from":[0.1,0,0],"to":[0.5,0,0],"radius":0.03}]}]})");

  const PlanResult r = Planner(c.model).plan({.start_position = vec({0, 0}), .goal_position = vec({0, 3.1})});
  EXPECT_EQ(r.status, PlanStatus::GoalInCollision);
  EXPECT_NE(r.message.find("a/l and b/l"), std::string::npos) << r.message;
}
