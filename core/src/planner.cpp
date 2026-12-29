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
  auto require = [](bool ok, const char* m) {
    if (!ok) {
      throw std::invalid_argument(m);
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
    Validation v;
    v.message = "trajectory is empty or does not match the robot";
    return v;
  }

  // Check the limits, then check for contact (floor 0 on every pair).
  Validation v = validateLimits(model_, traj);
  const std::vector<double> floors(model_.pairs.size(), 0.0);
  recordClearance(model_, checkTrajectory(model_, floors, traj), v);
  return v;
}

PlanResult Planner::plan(const PlanRequest& req) const {
  const auto t0 = Clock::now();
  const std::chrono::duration<double> max_time(options_.max_time);
  const auto deadline = t0 + std::chrono::duration_cast<Clock::duration>(max_time);

  const int n = model_.numDofs();
  PlanResult result;
  auto finish = [&](PlanStatus status, std::string message) {
    result.status = status;
    result.message = std::move(message);
    result.solve_time = std::chrono::duration<double>(Clock::now() - t0).count();
    return result;
  };
  auto invalid = [&](std::string m) { return finish(PlanStatus::InvalidRequest, std::move(m)); };

  // Copy the request into bc. Omitted optional vectors become zero.
  Boundary bc;
  auto load = [&](const VecX& in, VecX& out, bool optional) {
    const bool omitted = optional && in.size() == 0;
    out = in;
    if (omitted) {
      out = VecX::Zero(n);
    }
    return out.size() == n && out.allFinite();
  };
  const bool start_ok = load(req.start_position, bc.q0, false) &&
                        load(req.start_velocity, bc.v0, true) &&
                        load(req.start_acceleration, bc.a0, true);
  const bool goal_ok = load(req.goal_position, bc.q1, false) &&
                       load(req.goal_velocity, bc.v1, true);
  if (!start_ok || !goal_ok) {
    return invalid("every state vector needs " + std::to_string(n) + " finite values");
  }

  auto validScale = [](double scale) { return scale > 0 && scale <= 1; };
  if (!validScale(req.velocity_scale) || !validScale(req.acceleration_scale)) {
    return invalid("velocity_scale and acceleration_scale must be in (0, 1]");
  }

  std::vector<Limits> limits;
  std::string too_fast;
  for (int d = 0; d < n; ++d) {
    Limits l = model_.dofs[d].limits;
    const std::string& name = model_.dofs[d].name;

    // Absorb encoder noise at the ends of travel, but reject real violations.
    const double slop = 1e-3 * (l.upper - l.lower);
    if (bc.q1[d] < l.lower - kPositionTolerance || bc.q1[d] > l.upper + kPositionTolerance) {
      return invalid("goal position of " + name + " is outside its range");
    }
    if (bc.q0[d] < l.lower - slop || bc.q0[d] > l.upper + slop) {
      return invalid("start position of " + name + " is outside its range");
    }

    bc.q0[d] = std::clamp(bc.q0[d], l.lower, l.upper);
    bc.q1[d] = std::clamp(bc.q1[d], l.lower, l.upper);
    const double top_speed = l.velocity * (1 + kLimitTolerance);
    if (std::abs(bc.v0[d]) > top_speed || std::abs(bc.v1[d]) > top_speed) {
      return invalid("start or goal velocity of " + name + " exceeds its limit");
    }

    // Distance left in the direction it is moving.
    const double room = bc.v0[d] > 0 ? l.upper - bc.q0[d] : bc.q0[d] - l.lower;
    if (req.start_acceleration.size() == 0 && bc.v0[d] != 0) {
      // Unknown: assume it is already braking just enough to stop within its
      // range. Assuming zero would make a joint near the end of travel overrun.
      const double brake = bc.v0[d] * bc.v0[d] / (2 * std::max(room, 1e-9));
      bc.a0[d] = -std::copysign(std::min(brake, l.acceleration), bc.v0[d]);
    }

    if (std::abs(bc.a0[d]) > l.acceleration * (1 + kLimitTolerance)) {
      return invalid("start acceleration of " + name + " exceeds its limit");
    }

    // Never demand less speed than the robot already has.
    l.velocity = std::max({l.velocity * req.velocity_scale, std::abs(bc.v0[d]), std::abs(bc.v1[d])});
    l.acceleration = std::max(l.acceleration * req.acceleration_scale, std::abs(bc.a0[d]));
    limits.push_back(l);

    // Record the first joint that cannot stop within its range. Reported after the collision checks.
    const double needed = bc.v0[d] * bc.v0[d] / (2 * l.acceleration);
    if (needed > room + kPositionTolerance && too_fast.empty()) {
      too_fast = name + " is moving too fast at the start to stop within its range: it needs " +
                 percent(needed / std::max(room, 1e-9)) + " of the distance left";
    }
  }

  // Hold each pair's margin, unless the start or goal is itself closer.
  const int np = static_cast<int>(model_.pairs.size());
  std::vector<double> floors(np);

  const Kinematics k0 = model_.forward(bc.q0);
  const Kinematics k1 = model_.forward(bc.q1);
  for (int p = 0; p < np; ++p) {
    const double margin = model_.pairs[p].margin;
    const double d0 = model_.pairDistance(p, k0, margin + 0.01).value;
    const double d1 = model_.pairDistance(p, k1, margin + 0.01).value;

    if (d0 <= 0) {
      return finish(PlanStatus::StartInCollision, model_.pairName(p) + " collide at the start");
    }
    if (d1 <= 0) {
      return finish(PlanStatus::GoalInCollision, model_.pairName(p) + " collide at the goal");
    }

    floors[p] = std::min({margin, d0, d1});
  }

  // Start equals goal and the arm is at rest: return a zero-length trajectory.
  const int S = options_.segments;
  const VecX delta = bc.q1 - bc.q0;
  const bool no_distance = delta.cwiseAbs().maxCoeff() < 1e-9;
  const bool at_rest = bc.v0.isZero(1e-9) && bc.a0.isZero(1e-9) && bc.v1.isZero(1e-9);
  if (no_distance && at_rest) {
    MatX c = bc.q1.replicate(1, S + 3);
    result.trajectory = Trajectory(c, 0.0);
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
    MatX c = seed;
    double h = duration / S;
    result.iterations += optimize(model_, options_, bc, limits, floors, deadline, c, h);
    if (!c.allFinite() || !std::isfinite(h)) {
      return;
    }

    // Slow down slightly if that is what it takes to meet every limit exactly.
    Validation v;
    for (int k = 0; k < 8; ++k) {
      bc.apply(c, h);
      v = validateLimits(model_, Trajectory(c, h));
      if (v.within_limits) {
        break;
      }

      // Velocity scales with 1/h, acceleration with 1/h^2 and jerk with 1/h^3.
      const double motion = std::max({v.velocity.maxCoeff(), std::sqrt(v.acceleration.maxCoeff()),
                                      std::cbrt(v.jerk.maxCoeff())});
      const double motor = std::max({v.voltage.maxCoeff(), v.stator_current.maxCoeff(),
                                     v.supply_current.maxCoeff()});
      const double r = std::max(motion, motor);
      if (r > 2 || r <= 1) {
        break;
      }
      h *= r + 1e-4;
    }

    const Trajectory traj(c, h);
    const ClearanceResult clearance = checkTrajectory(model_, floors, traj);
    recordClearance(model_, clearance, v);

    // Invalid: keep the message of the least severe failure. Valid: keep the shortest.
    if (!v.ok()) {
      const double s = severity(model_, v, clearance.slack);
      if (s < least) {
        least = s;
        failure = "in the closest attempt, " + v.message;
      }
    } else if (result.trajectory.empty() || traj.duration() < result.trajectory.duration()) {
      result.trajectory = traj;
      result.validation = v;
    }
  };

  // Optimize the straight line even if it collides: the optimizer can bend it around.
  const ClearanceResult line = checkLine(model_, floors, bc.q0, bc.q1);
  const bool direct = line.clear;
  attempt(lineSeed(bc.q0, bc.q1, S), 1.3 * moveTime(limits, bc.v0, bc.q0, bc.q1));

  // If the line collides or the optimizer failed, seed from RRT paths.
  if (!direct || result.trajectory.empty()) {
    std::mt19937 rng(options_.random_seed);
    for (int k = 1; k < options_.max_seeds && Clock::now() < deadline; ++k) {
      const auto path = findPath(model_, limits, floors, bc.q0, bc.q1, rng, deadline);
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
      const MatX seed = pathSeed(path, limits, bc.v0, S, travel_time);
      attempt(seed, 1.3 * travel_time);
    }
  }

  // Return the shortest valid trajectory, else the failure's root cause if one is found.
  if (!result.trajectory.empty()) {
    return finish(PlanStatus::Success, "");
  }
  if (auto cause = diagnose(model_, limits, floors, bc); !cause.empty()) {
    return finish(PlanStatus::NoSolution, cause);
  }
  if (Clock::now() >= deadline) {
    return finish(PlanStatus::Timeout, "ran out of time: " + failure);
  }
  return finish(PlanStatus::NoSolution, failure);
}

}  // namespace swoop
