#include "swoop/planner.hpp"

#include <cmath>
#include <random>
#include <stdexcept>
#include <utility>

#include "swoop/internal/attempts.hpp"
#include "swoop/internal/clearance.hpp"
#include "swoop/internal/diagnose.hpp"
#include "swoop/internal/limits.hpp"
#include "swoop/internal/path_search.hpp"
#include "swoop/internal/request.hpp"
#include "swoop/internal/seeds.hpp"

namespace swoop {
namespace {

constexpr double kLongestMaxTime = 3600;  // s; a huge one would overflow the clock

}  // namespace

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
  require(options_.max_time > 0 && options_.max_time <= kLongestMaxTime,
          "planner.max_time must be above 0 and at most 3600 s");
  require(options_.smoothness > 0, "planner.smoothness must be > 0");
  require(options_.max_seeds >= 1, "planner.max_seeds must be >= 1");
  require(options_.max_iterations >= 1, "planner.max_iterations must be >= 1");
  require(options_.limit_headroom > 0 && options_.limit_headroom < 0.5,
          "planner.limit_headroom must be in (0, 0.5)");

  model_.finalize();
  require(model_.numDofs() <= 16, "at most 16 actuated joints are supported");
}

Validation Planner::validate(const Trajectory& trajectory) const {
  const MatX& points = trajectory.controlPoints();
  if (trajectory.empty() || points.rows() != model_.numDofs() || !points.allFinite()) {
    Validation validation;
    validation.message = "trajectory is empty or does not match the robot";
    return validation;
  }

  // Only a motion that stays where it is can take no time.
  const double segment_time = trajectory.segmentTime();
  const bool stationary = points == points.col(0).replicate(1, points.cols());
  const bool valid_time = segment_time > 0 || (segment_time == 0 && stationary);
  if (!valid_time || !std::isfinite(trajectory.duration())) {
    Validation validation;
    validation.message = "trajectory has an invalid segment time";
    return validation;
  }

  // How fast shapes can approach each other is only known within the joints' ranges, so do not
  // look for contact in a motion that leaves them.
  Validation validation = validateLimits(model_, jointLimits(model_), trajectory);
  if (validation.position_violation.maxCoeff() > kPositionTolerance) {
    return validation;
  }

  const std::vector<double> floors(model_.pairs.size(), 0.0);
  recordClearance(model_, trajectory, checkTrajectory(model_, floors, trajectory), validation);
  return validation;
}

PlanResult Planner::plan(const PlanRequest& request) const {
  const auto start_time = Clock::now();
  const std::chrono::duration<double> max_time(options_.max_time);
  const auto deadline = start_time + std::chrono::duration_cast<Clock::duration>(max_time);

  PlanResult result;
  auto finish = [&](PlanStatus status, std::string message) {
    result.status = status;
    result.message = std::move(message);
    result.solve_time = std::chrono::duration<double>(Clock::now() - start_time).count();
    return result;
  };
  auto reject = [&](Failure failure) { return finish(failure.status, std::move(failure.message)); };

  Boundary boundary;
  if (auto failure = loadRequest(model_, request, boundary)) {
    return reject(*failure);
  }
  const std::vector<Limits> limits = scaleLimits(model_, request, boundary);

  std::vector<double> floors;
  if (auto failure = findFloors(model_, boundary, floors)) {
    return reject(*failure);
  }

  const int segments = options_.segments;
  if (isAtGoal(boundary)) {
    const MatX points = boundary.goal_position.replicate(1, segments + 3);
    const Trajectory trajectory(points, 0.0);
    const Validation validation = validate(trajectory);
    if (!validation.ok()) {
      const std::string cause = diagnose(model_, limits, floors, boundary);
      return finish(PlanStatus::NoSolution, cause.empty() ? validation.message : cause);
    }

    result.trajectory = trajectory;
    result.validation = validation;
    return finish(PlanStatus::Success, "already at the goal");
  }

  if (const std::string overrun = findOverrun(model_, limits, boundary); !overrun.empty()) {
    return finish(PlanStatus::NoSolution, overrun);
  }

  // Optimize the straight line even if it collides: the optimizer can bend it around.
  Attempts attempts(model_, options_, boundary, limits, floors, deadline);
  const ClearanceResult line =
      checkLine(model_, floors, boundary.start_position, boundary.goal_position);
  attempts.run(lineSeed(boundary.start_position, boundary.goal_position, segments),
               1.3 * moveTime(limits, boundary.start_velocity, boundary.start_position,
                              boundary.goal_position));

  // If the line collides or the optimizer failed, seed from RRT paths.
  if (!line.clear || attempts.trajectory().empty()) {
    std::mt19937 rng(options_.random_seed);
    while (attempts.seeds < options_.max_seeds && Clock::now() < deadline) {
      const auto path = findPath(model_, limits, floors, boundary.start_position,
                                 boundary.goal_position, rng, deadline);
      if (path.empty()) {
        if (Clock::now() < deadline) {
          attempts.failure = "no collision-free path found";
          if (!line.clear) {
            attempts.failure += "; the direct one is blocked by " + model_.pairName(line.pair);
          }
        }
        break;
      }

      // Start 30% slower than the path's minimum time.
      double travel_time = 0;
      const MatX points = pathSeed(path, limits, boundary.start_velocity, segments, travel_time);
      attempts.run(points, 1.3 * travel_time);
    }
  }

  result.seeds = attempts.seeds;
  result.iterations = attempts.iterations;
  if (!attempts.trajectory().empty()) {
    result.trajectory = attempts.trajectory();
    result.validation = attempts.validation();
    return finish(PlanStatus::Success, "");
  }

  // Prefer the failure's root cause, if one is found.
  if (auto cause = diagnose(model_, limits, floors, boundary); !cause.empty()) {
    return finish(PlanStatus::NoSolution, cause);
  }
  if (Clock::now() >= deadline) {
    return finish(PlanStatus::Timeout, "ran out of time: " + attempts.failure);
  }
  return finish(PlanStatus::NoSolution, attempts.failure);
}

}  // namespace swoop
