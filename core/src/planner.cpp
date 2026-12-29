#include "swoop/planner.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

#include "swoop/internal/clearance.hpp"
#include "swoop/internal/diagnose.hpp"
#include "swoop/internal/limits.hpp"
#include "swoop/internal/optimizer.hpp"
#include "swoop/internal/path_search.hpp"
#include "swoop/internal/seeds.hpp"

namespace swoop {

Planner::Planner(RobotModel model, PlannerOptions options)
    : model_(std::move(model)),
      options_(options) {
  auto require = [](bool condition, const char* message) {
    if (!condition) {
      throw std::invalid_argument(message);
    }
  };
  require(options_.segments >= 8 && options_.segments <= 512,
          "planner.segments must be between 8 and 512");
  require(options_.max_time > 0, "planner.max_time must be > 0");
  require(options_.smoothness > 0, "planner.smoothness must be > 0");
  require(options_.max_seeds >= 1, "planner.max_seeds must be >= 1");
  require(options_.max_iterations >= 1, "planner.max_iterations must be >= 1");
  require(options_.limit_headroom > 0 && options_.limit_headroom < 0.5,
          "planner.limit_headroom must be in (0, 0.5)");

  model_.finalize();
  require(model_.numDofs() <= 16, "at most 16 actuated joints are supported");
}

Validation Planner::validate(const Trajectory& traj) const {
  const MatX& points = traj.controlPoints();
  if (traj.empty() || points.rows() != model_.numDofs() || !points.allFinite()) {
    Validation validation;
    validation.message = "trajectory is empty or does not match the robot";
    return validation;
  }

  // Check the limits, then check for contact (floor 0 on every pair).
  Validation validation = validateLimits(model_, traj);
  const std::vector<double> floors(model_.pairs.size(), 0.0);
  recordClearance(model_, checkTrajectory(model_, floors, traj), validation);
  return validation;
}

PlanResult Planner::plan(const PlanRequest& req) const {
  const auto start_time = Clock::now();
  const std::chrono::duration<double> max_time(options_.max_time);
  const auto deadline = start_time + std::chrono::duration_cast<Clock::duration>(max_time);

  const int joint_count = model_.numDofs();
  PlanResult result;
  auto finish = [&](PlanStatus status, std::string message) {
    result.status = status;
    result.message = std::move(message);
    result.solve_time = std::chrono::duration<double>(Clock::now() - start_time).count();
    return result;
  };
  auto invalid = [&](std::string message) {
    return finish(PlanStatus::InvalidRequest, std::move(message));
  };

  // Copy the request into boundary. Omitted optional vectors become zero.
  Boundary boundary;
  auto load = [&](const VecX& given, VecX& out, bool optional) {
    const bool omitted = optional && given.size() == 0;
    out = given;
    if (omitted) {
      out = VecX::Zero(joint_count);
    }
    return out.size() == joint_count && out.allFinite();
  };
  const bool start_ok = load(req.start_position, boundary.start_position, false) &&
                        load(req.start_velocity, boundary.start_velocity, true) &&
                        load(req.start_acceleration, boundary.start_acceleration, true);
  const bool goal_ok = load(req.goal_position, boundary.goal_position, false) &&
                       load(req.goal_velocity, boundary.goal_velocity, true);
  if (!start_ok || !goal_ok) {
    return invalid("every state vector needs " + std::to_string(joint_count) + " finite values");
  }

  auto valid_scale = [](double scale) { return scale > 0 && scale <= 1; };
  if (!valid_scale(req.velocity_scale) || !valid_scale(req.acceleration_scale)) {
    return invalid("velocity_scale and acceleration_scale must be in (0, 1]");
  }

  std::vector<Limits> limits;
  std::string too_fast;
  for (int joint = 0; joint < joint_count; ++joint) {
    Limits joint_limits = model_.dofs[joint].limits;
    const std::string& name = model_.dofs[joint].name;

    // Absorb encoder noise at the ends of travel, but reject real violations.
    const double slop = 1e-3 * (joint_limits.upper - joint_limits.lower);
    if (boundary.goal_position[joint] < joint_limits.lower - kPositionTolerance ||
        boundary.goal_position[joint] > joint_limits.upper + kPositionTolerance) {
      return invalid("goal position of " + name + " is outside its range");
    }
    if (boundary.start_position[joint] < joint_limits.lower - slop ||
        boundary.start_position[joint] > joint_limits.upper + slop) {
      return invalid("start position of " + name + " is outside its range");
    }

    boundary.start_position[joint] =
        std::clamp(boundary.start_position[joint], joint_limits.lower, joint_limits.upper);
    boundary.goal_position[joint] =
        std::clamp(boundary.goal_position[joint], joint_limits.lower, joint_limits.upper);
    const double top_speed = joint_limits.velocity * (1 + kLimitTolerance);
    if (std::abs(boundary.start_velocity[joint]) > top_speed ||
        std::abs(boundary.goal_velocity[joint]) > top_speed) {
      return invalid("start or goal velocity of " + name + " exceeds its limit");
    }

    // Distance left in the direction it is moving.
    const double room = boundary.start_velocity[joint] > 0
                            ? joint_limits.upper - boundary.start_position[joint]
                            : boundary.start_position[joint] - joint_limits.lower;
    if (req.start_acceleration.size() == 0 && boundary.start_velocity[joint] != 0) {
      // Unknown: assume it is already braking just enough to stop within its
      // range. Assuming zero would make a joint near the end of travel overrun.
      const double brake = boundary.start_velocity[joint] * boundary.start_velocity[joint] /
                           (2 * std::max(room, 1e-9));
      boundary.start_acceleration[joint] = -std::copysign(
          std::min(brake, joint_limits.acceleration), boundary.start_velocity[joint]);
    }

    if (std::abs(boundary.start_acceleration[joint]) >
        joint_limits.acceleration * (1 + kLimitTolerance)) {
      return invalid("start acceleration of " + name + " exceeds its limit");
    }

    // Never demand less speed than the robot already has.
    joint_limits.velocity = std::max({joint_limits.velocity * req.velocity_scale,
                                      std::abs(boundary.start_velocity[joint]),
                                      std::abs(boundary.goal_velocity[joint])});
    joint_limits.acceleration = std::max(joint_limits.acceleration * req.acceleration_scale,
                                         std::abs(boundary.start_acceleration[joint]));
    limits.push_back(joint_limits);

    // Record the first joint that cannot stop within its range. Reported after the collision
    // checks.
    const double needed = boundary.start_velocity[joint] * boundary.start_velocity[joint] /
                          (2 * joint_limits.acceleration);
    if (needed > room + kPositionTolerance && too_fast.empty()) {
      too_fast = name + " is moving too fast at the start to stop within its range: it needs " +
                 percent(needed / std::max(room, 1e-9)) + " of the distance left";
    }
  }

  // Hold each pair's margin, unless the start or goal is itself closer.
  const int pair_count = static_cast<int>(model_.pairs.size());
  std::vector<double> floors(pair_count);

  const Kinematics start_kin = model_.forward(boundary.start_position);
  const Kinematics goal_kin = model_.forward(boundary.goal_position);
  for (int pair = 0; pair < pair_count; ++pair) {
    const double margin = model_.pairs[pair].margin;
    const double start_distance = model_.pairDistance(pair, start_kin, margin + 0.01).value;
    const double goal_distance = model_.pairDistance(pair, goal_kin, margin + 0.01).value;

    if (start_distance <= 0) {
      return finish(PlanStatus::StartInCollision, model_.pairName(pair) + " collide at the start");
    }
    if (goal_distance <= 0) {
      return finish(PlanStatus::GoalInCollision, model_.pairName(pair) + " collide at the goal");
    }

    floors[pair] = std::min({margin, start_distance, goal_distance});
  }

  // Start equals goal and the arm is at rest: return a zero-length trajectory.
  const int segments = options_.segments;
  const VecX delta = boundary.goal_position - boundary.start_position;
  const bool no_distance = delta.cwiseAbs().maxCoeff() < 1e-9;
  const bool at_rest = boundary.start_velocity.isZero(1e-9) &&
                       boundary.start_acceleration.isZero(1e-9) &&
                       boundary.goal_velocity.isZero(1e-9);
  if (no_distance && at_rest) {
    MatX points = boundary.goal_position.replicate(1, segments + 3);
    result.trajectory = Trajectory(points, 0.0);
    result.validation = validate(result.trajectory);
    return finish(PlanStatus::Success, "already at the goal");
  }

  if (!too_fast.empty()) {
    return finish(PlanStatus::NoSolution, too_fast);
  }

  // attempt() optimizes one seed and keeps the result if it is the shortest valid one.
  std::string failure = "optimizer did not reach a feasible trajectory";
  double least = kInf;  // severity of the best failed attempt
  auto attempt = [&](const MatX& seed, double duration) {
    ++result.seeds;
    MatX points = seed;
    double segment_time = duration / segments;
    result.iterations +=
        optimize(model_, options_, boundary, limits, floors, deadline, points, segment_time);
    if (!points.allFinite() || !std::isfinite(segment_time)) {
      return;
    }

    // Slow down slightly if that is what it takes to meet every limit exactly.
    Validation validation;
    for (int k = 0; k < 8; ++k) {
      boundary.apply(points, segment_time);
      validation = validateLimits(model_, Trajectory(points, segment_time));
      if (validation.within_limits) {
        break;
      }

      // Velocity scales with 1/h, acceleration with 1/h^2 and jerk with 1/h^3.
      const double motion =
          std::max({validation.velocity.maxCoeff(), std::sqrt(validation.acceleration.maxCoeff()),
                    std::cbrt(validation.jerk.maxCoeff())});
      const double motor =
          std::max({validation.voltage.maxCoeff(), validation.stator_current.maxCoeff(),
                    validation.supply_current.maxCoeff()});
      const double excess = std::max(motion, motor);
      if (excess > 2 || excess <= 1) {
        break;
      }
      segment_time *= excess + 1e-4;
    }

    const Trajectory traj(points, segment_time);
    const ClearanceResult clearance = checkTrajectory(model_, floors, traj);
    recordClearance(model_, clearance, validation);

    // Invalid: keep the message of the least severe failure. Valid: keep the shortest.
    if (!validation.ok()) {
      const double failure_severity = severity(model_, validation, clearance.slack);
      if (failure_severity < least) {
        least = failure_severity;
        failure = "in the closest attempt, " + validation.message;
      }
    } else if (result.trajectory.empty() || traj.duration() < result.trajectory.duration()) {
      result.trajectory = traj;
      result.validation = validation;
    }
  };

  // Optimize the straight line even if it collides: the optimizer can bend it around.
  const ClearanceResult line =
      checkLine(model_, floors, boundary.start_position, boundary.goal_position);
  const bool direct = line.clear;
  attempt(lineSeed(boundary.start_position, boundary.goal_position, segments),
          1.3 * moveTime(limits, boundary.start_velocity, boundary.start_position,
                         boundary.goal_position));

  // If the line collides or the optimizer failed, seed from RRT paths.
  if (!direct || result.trajectory.empty()) {
    std::mt19937 rng(options_.random_seed);
    for (int k = 1; k < options_.max_seeds && Clock::now() < deadline; ++k) {
      const auto path = findPath(model_, limits, floors, boundary.start_position,
                                 boundary.goal_position, rng, deadline);
      if (path.empty()) {
        if (Clock::now() < deadline) {
          failure = "no collision-free path found";
          if (!direct) {
            failure += "; the direct one is blocked by " + model_.pairName(line.pair);
          }
        }
        break;
      }

      // Start 30% slower than the path's minimum time.
      double travel_time;
      const MatX seed = pathSeed(path, limits, boundary.start_velocity, segments, travel_time);
      attempt(seed, 1.3 * travel_time);
    }
  }

  // Return the shortest valid trajectory, else the failure's root cause if one is found.
  if (!result.trajectory.empty()) {
    return finish(PlanStatus::Success, "");
  }
  if (auto cause = diagnose(model_, limits, floors, boundary); !cause.empty()) {
    return finish(PlanStatus::NoSolution, cause);
  }
  if (Clock::now() >= deadline) {
    return finish(PlanStatus::Timeout, "ran out of time: " + failure);
  }
  return finish(PlanStatus::NoSolution, failure);
}

}  // namespace swoop
