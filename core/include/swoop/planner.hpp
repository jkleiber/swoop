#pragma once
#include <string>
#include <utility>

#include "swoop/model.hpp"

namespace swoop {

/// One value per joint, in the order of RobotModel::dofs: the stages with their own limits, in file
/// order. Units are m or rad, and seconds.
struct State {
  VecX position, velocity, acceleration;
};

/// Uniform cubic B-spline in joint space. Acceleration is continuous and
/// piecewise linear, so it is safe to use as feedforward at any sample rate.
class Trajectory {
 public:
  Trajectory() = default;
  Trajectory(MatX control_points, double segment_time)
      : points_(std::move(control_points)),
        segment_time_(segment_time) {}

  bool empty() const { return points_.cols() < 4; }
  int segments() const { return empty() ? 0 : static_cast<int>(points_.cols()) - 3; }
  double segmentTime() const { return segment_time_; }
  double duration() const { return segments() * segment_time_; }
  const MatX& controlPoints() const { return points_; }  // dofs x (segments + 3)

  /// Time is clamped to [0, duration].
  State sample(double time) const;

 private:
  MatX points_;
  double segment_time_ = 0;
};

struct PlannerOptions {
  int segments = 32;             // spline segments per trajectory
  double max_time = 0.25;        // seconds of planning before giving up, at most 3600
  double smoothness = 1e-3;      // weight on changes in acceleration, vs. duration
  int max_seeds = 4;             // most initial guesses: the straight line, then searched paths
  int max_iterations = 200;      // Newton steps per seed
  double limit_headroom = 0.01;  // fraction of each limit reserved by the optimizer
  unsigned random_seed = 1;      // plans are reproducible for a given seed
};

struct PlanRequest {
  VecX start_position;
  VecX start_velocity;  // empty means zero

  // Empty means unknown: each joint is assumed to be braking just enough to stop
  // within its range. A joint at rest gets zero.
  VecX start_acceleration;
  VecX goal_position;
  VecX goal_velocity;  // empty means zero

  // In (0, 1]; they scale every velocity and acceleration limit. A motion that starts at rest
  // stays within the scaled limits, unless goal_velocity is itself faster. If the arm is already
  // moving, a plan may exceed them where it has to, but never the full limits. Planning can also
  // fail then; try again with a scale of 1.
  double velocity_scale = 1;
  double acceleration_scale = 1;
};

enum class PlanStatus {
  Success = 0,
  InvalidRequest = 1,
  StartInCollision = 2,
  GoalInCollision = 3,
  NoSolution = 4,
  Timeout = 5,
};
const char* toString(PlanStatus status);

/// Independent check of a trajectory against the full (unscaled) model limits.
/// Collision checking is continuous: it cannot step over thin obstacles.
struct Validation {
  bool collision_free = false;
  bool within_limits = false;
  bool ok() const { return collision_free && within_limits; }

  // The pair of shapes that came nearest to its margin (in validate(), nearest to contact), and
  // the distance between them then, in m. If no pair came within 5 cm of that, this is one of the
  // nearer pairs, not always the nearest.
  int closest_pair = -1;
  double min_distance = kInf;

  VecX position_violation;  // m or rad outside the range

  // Peak |value| / limit per joint; 0 where the joint has no such limit.
  VecX velocity, acceleration, jerk, voltage, stator_current, supply_current;
  std::string message;  // first problem found, empty if ok
};

struct PlanResult {
  PlanStatus status = PlanStatus::NoSolution;
  std::string message;    // on failure, why, for showing to a person
  Trajectory trajectory;  // only set on Success
  Validation validation;  // only set on Success
  double solve_time = 0;  // seconds
  int iterations = 0;
  int seeds = 0;
  bool ok() const { return status == PlanStatus::Success; }
};

/// Minimum-time, collision-free point-to-point planner.
///
/// k-order Markov optimization (k = 3): costs and constraints each touch at most
/// four consecutive control points, giving a banded system solved in O(segments).
/// The timestep is optimized jointly with the path. An RRT-Connect search
/// supplies further initial guesses when the direct path is blocked.
///
/// plan() is const and holds no shared state, so one Planner may serve many threads.
class Planner {
 public:
  explicit Planner(RobotModel model, PlannerOptions options = {});

  const RobotModel& model() const { return model_; }
  const PlannerOptions& options() const { return options_; }

  PlanResult plan(const PlanRequest& request) const;

  /// Checks a trajectory against every limit, and for contact. Unlike plan(), it does not
  /// require the collision margins. A motion that leaves a joint's range fails without being
  /// checked for contact, so its collision_free is false.
  Validation validate(const Trajectory& trajectory) const;

 private:
  RobotModel model_;
  PlannerOptions options_;
};

}  // namespace swoop
