#include "swoop/internal/optimizer.hpp"

#include <algorithm>
#include <cmath>

#include "swoop/internal/banded.hpp"
#include "swoop/internal/clearance.hpp"
#include "swoop/internal/limits.hpp"

namespace swoop {
namespace {

// kDifference[n] holds the weights that turn control points into the n-th derivative's control
// values, in units of segment_time^-n.
constexpr double kDifference[4][4] = {{1, 0, 0, 0}, {-1, 1, 0, 0}, {1, -2, 1, 0}, {-1, 3, -3, 1}};

// Augmented-Lagrangian Gauss-Newton over the free control points and the
// logarithm of the segment time.
class Optimizer {
 public:
  Optimizer(const RobotModel& model, const PlannerOptions& options, const Boundary& boundary,
            const std::vector<Limits>& limits, const std::vector<double>& floors,
            Clock::time_point deadline)
      : model_(model),
        options_(options),
        boundary_(boundary),
        limits_(limits),
        floors_(floors),
        margins_(floors),
        deadline_(deadline),
        joint_count_(model.numDofs()),
        segments_(options.segments),
        variable_count_(joint_count_ * (segments_ - 3)),
        has_motors_(model.hasMotors()),
        system_(variable_count_, 4 * joint_count_ - 1),
        damping_floor_(variable_count_),
        trial_(joint_count_, segments_ + 3),
        point_derivatives_(joint_count_, segments_ + 3) {
    for (int i = 0; i < variable_count_; ++i) {
      const Limits& joint_limits = limits_[i % joint_count_];
      const double range = joint_limits.upper - joint_limits.lower;
      damping_floor_[i] = 1e-2 / (range * range);
    }
  }

  int iterations = 0;

  // Improves the points and segment time in place. The caller must validate the result.
  void solve(MatX& points, double& segment_time) {
    // Optimize the logarithm, so the segment time stays positive.
    double log_time = std::log(segment_time);
    initial_log_time_ = log_time;
    penalty_ = 10;
    multipliers_.clear();
    boundary_.apply(points, segment_time);

    const double tolerance = 0.5 * options_.limit_headroom;
    double best_violation = kInf;
    double previous_log_time = log_time;
    double damping = 1e-4;
    int stalled = 0;

    while (!expired()) {
      minimize(points, log_time, damping);
      const double violation = updateMultipliers(points, log_time);

      // Look between the knots once they are nearly clear.
      bool widened = false;
      if (violation < 0.1 && !model_.pairs.empty()) {
        widened = widenMargins(Trajectory(points, std::exp(log_time)));
      }

      // Converged: constraints hold and log_time changed by less than 0.003.
      if (!widened && violation < tolerance && std::abs(log_time - previous_log_time) < 3e-3) {
        break;
      }

      // Violation fell by less than 60%: raise the penalty weight.
      if (violation > 0.4 * best_violation) {
        penalty_ = std::min(penalty_ * 4, 1e4);
      }

      // Stop after 4 iterations in a row without a 20% reduction in violation.
      const bool improving = violation < tolerance || violation < 0.8 * best_violation;
      if (improving) {
        stalled = 0;
      } else {
        ++stalled;
      }
      if (stalled >= 4 && !widened) {
        break;  // locally infeasible
      }

      best_violation = std::min(best_violation, violation);
      previous_log_time = log_time;
    }

    // The optimizer may leave a point just outside the range. The curve stays inside it wherever
    // all of its control points do; the ones fixed by the boundary can still lie outside.
    for (int point = 3; point < segments_; ++point) {
      for (int joint = 0; joint < joint_count_; ++joint) {
        points(joint, point) =
            std::clamp(points(joint, point), limits_[joint].lower, limits_[joint].upper);
      }
    }
    segment_time = std::exp(log_time);
  }

 private:
  // Sparse gradient of one scalar with respect to the decision variables.
  struct Gradient {
    // At most 3 control points of 16 joints, or 4 of one joint.
    int variables[64];
    double values[64];
    int count = 0;
    double by_log_time = 0;
  };

  // The arm's motion at one spline knot, which depends on three control points.
  struct Knot {
    int first_point = 0;
    Kinematics kin;
    VecX position, velocity, acceleration, effort;
    bool has_effort_jacobian = false;  // whether effort_by_... are for this knot
  };

  bool expired() const {
    return iterations >= options_.max_iterations || Clock::now() >= deadline_;
  }

  // Takes up to 12 Gauss-Newton steps with fixed multipliers. The damping carries over from one
  // call to the next.
  void minimize(MatX& points, double& log_time, double& damping) {
    for (int inner = 0; inner < 12 && !expired(); ++inner) {
      const double cost = evaluate(points, log_time, true);
      ++iterations;

      // Solve for the step, raising the damping until the system is positive definite.
      double log_time_step = 0;
      bool solved = system_.solve(damping, damping_floor_, 1.0, step_, log_time_step);
      while (!solved && damping < 1e8) {
        damping = std::max(damping * 10, 1e-8);
        solved = system_.solve(damping, damping_floor_, 1.0, step_, log_time_step);
      }
      if (!solved) {
        return;  // the costs are so large that they overflow
      }

      // Cap the change in log_time at 0.7, and compute the cost's slope along the step.
      double alpha = std::min(1.0, 0.7 / std::max(std::abs(log_time_step), 1e-12));
      double slope = -system_.rhs_corner * log_time_step;
      for (int i = 0; i < variable_count_; ++i) {
        slope -= system_.rhs[i] * step_[i];
      }

      // Line search: shorten alpha until the cost decreases enough (Armijo condition).
      double new_cost = kInf;
      bool accepted = false;
      for (int attempt = 0; attempt < 5; ++attempt) {
        const double trial_log_time = log_time + alpha * log_time_step;
        trial_ = points;
        for (int i = 0; i < variable_count_; ++i) {
          trial_(i % joint_count_, 3 + i / joint_count_) += alpha * step_[i];
        }
        boundary_.apply(trial_, std::exp(trial_log_time));

        new_cost = evaluate(trial_, trial_log_time, false);
        if (new_cost <= cost + 1e-4 * alpha * slope) {
          accepted = true;
          break;
        }

        // Minimizer of the parabola through cost, slope and new_cost.
        const double minimizer = -slope * alpha * alpha / (2 * (new_cost - cost - slope * alpha));
        alpha = std::clamp(minimizer, 0.1 * alpha, 0.6 * alpha);
      }

      // Line search failed: raise the damping and solve again.
      if (!accepted) {
        if (damping > 1e3) {
          return;
        }
        damping = std::max(damping * 30, 1e-4);
        continue;
      }

      // Accept the step. Lower the damping after a long step, raise it after a short one.
      points.swap(trial_);
      log_time += alpha * log_time_step;
      if (alpha > 0.5) {
        damping = std::max(damping * 0.2, 1e-7);
      } else {
        damping *= 2;
      }

      // Stop when the cost falls by less than 0.03%.
      if (cost - new_cost < 3e-4 * (1 + std::abs(cost))) {
        return;
      }
    }
  }

  // Raises the multiplier of every broken constraint, and returns the largest violation.
  double updateMultipliers(const MatX& points, double log_time) {
    evaluate(points, log_time, false);

    double violation = 0;
    for (size_t i = 0; i < constraint_values_.size(); ++i) {
      violation = std::max(violation, constraint_values_[i]);
      multipliers_[i] = std::max(0.0, multipliers_[i] + penalty_ * constraint_values_[i]);
    }
    return violation;
  }

  // Collisions are only constrained at the knots. Where the curve cuts a corner between two of
  // them, asks for correspondingly more room at the knots. Returns whether any margin changed.
  bool widenMargins(const Trajectory& trajectory) {
    const ClearanceResult clearance = checkTrajectory(model_, floors_, trajectory);
    bool widened = false;
    for (size_t pair = 0; pair < floors_.size(); ++pair) {
      const double deficit = -clearance.pair_slack[pair] - kClearanceTolerance;
      if (deficit <= 0 || margins_[pair] > floors_[pair] + 0.1) {
        continue;
      }
      margins_[pair] += 1.2 * deficit + 5e-4;
      widened = true;
    }
    return widened;
  }

  // Cost of a trajectory. With `assemble`, also builds the linear system for a step.
  double evaluate(const MatX& points, double log_time, bool assemble) {
    const double segment_time = std::exp(log_time);
    cost_ = 0;
    assembling_ = assemble;
    constraint_values_.clear();
    if (assembling_) {
      system_.clear();
      boundary_.derivative(point_derivatives_, segment_time);
    }

    // Objective: duration, relative to its initial value.
    const double time_cost = std::exp(log_time - initial_log_time_);
    cost_ += time_cost;
    if (assembling_) {
      system_.corner += time_cost;
      system_.rhs_corner -= time_cost;
    }

    for (int joint = 0; joint < joint_count_; ++joint) {
      addJointLimits(points, segment_time, joint);
      addSmoothness(points, segment_time, joint);
    }

    // Collisions and motor limits are evaluated at every knot between the two ends.
    if (!has_motors_ && model_.pairs.empty()) {
      return cost_;
    }
    for (int i = 1; i < segments_; ++i) {
      knot_.first_point = i;
      knot_.position = (points.col(i) + 4 * points.col(i + 1) + points.col(i + 2)) / 6;
      model_.forward(knot_.position, knot_.kin);
      addCollisions();

      if (has_motors_) {
        knot_.velocity = (points.col(i + 2) - points.col(i)) / (2 * segment_time);
        knot_.acceleration = (points.col(i + 2) - 2 * points.col(i + 1) + points.col(i)) /
                             (segment_time * segment_time);
        addMotorLimits(segment_time);
      }
    }
    return cost_;
  }

  // Constrains one joint's position, velocity, acceleration and jerk.
  void addJointLimits(const MatX& points, double segment_time, int joint) {
    const Limits& limits = limits_[joint];

    // Scale positions by the joint's range.
    const double range = limits.upper - limits.lower;
    for (int point = 3; point < segments_; ++point) {
      constrain((points(joint, point) - limits.upper) / range,
                [&](Gradient& gradient) { addPoint(gradient, point, joint, 1 / range); });
      constrain((limits.lower - points(joint, point)) / range,
                [&](Gradient& gradient) { addPoint(gradient, point, joint, -1 / range); });
    }

    // Skip the control values that the boundary state alone decides.
    addDerivativeLimit(points, segment_time, joint, 1, limits.velocity, 2);
    addDerivativeLimit(points, segment_time, joint, 2, limits.acceleration, 1);
    addDerivativeLimit(points, segment_time, joint, 3, limits.jerk, 0);
  }

  // Constrains the control values of the spline's order-th derivative, from `first` to the last
  // segment. They bound the curve between knots as well as at them.
  void addDerivativeLimit(const MatX& points, double segment_time, int joint, int order,
                          double limit, int first) {
    if (!std::isfinite(limit)) {
      return;
    }

    // Keep ratio = derivative / limit within [-1, 1].
    const double scale = 1 / (usableFraction() * limit * std::pow(segment_time, order));
    for (int i = first; i < segments_; ++i) {
      double ratio = 0;
      for (int term = 0; term <= order; ++term) {
        ratio += kDifference[order][term] * points(joint, i + term);
      }
      ratio *= scale;

      for (const double sign : {1.0, -1.0}) {
        constrain(sign * ratio - 1, [&](Gradient& gradient) {
          for (int term = 0; term <= order; ++term) {
            addPoint(gradient, i + term, joint, sign * scale * kDifference[order][term]);
          }
          gradient.by_log_time -= sign * order * ratio;
        });
      }
    }
  }

  // Adds a small cost on one joint's jerk.
  void addSmoothness(const MatX& points, double segment_time, int joint) {
    const double scale = 1 / (limits_[joint].acceleration * segment_time * segment_time);
    for (int i = 0; i < segments_; ++i) {
      // Change in acceleration over the segment, relative to the limit.
      double ratio = 0;
      for (int term = 0; term < 4; ++term) {
        ratio += kDifference[3][term] * points(joint, i + term);
      }
      ratio *= scale;
      cost_ += 0.5 * options_.smoothness * ratio * ratio;

      if (assembling_) {
        gradient_.count = 0;
        gradient_.by_log_time = -2 * ratio;
        for (int term = 0; term < 4; ++term) {
          addPoint(gradient_, i + term, joint, scale * kDifference[3][term]);
        }
        accumulate(gradient_, options_.smoothness, options_.smoothness * ratio);
      }
    }
  }

  // Constrains every pair of shapes to its margin at the current knot.
  void addCollisions() {
    constexpr double kScale = 0.05;  // metres of violation comparable to 100% of a limit
    const int first_point = knot_.first_point;
    for (int pair = 0; pair < static_cast<int>(model_.pairs.size()); ++pair) {
      const Distance distance = model_.pairDistance(pair, knot_.kin, margins_[pair] + kScale);
      constrain((margins_[pair] - distance.value) / kScale, [&](Gradient& gradient) {
        by_position_.setZero(joint_count_);
        model_.addDistanceGradient(pair, knot_.kin, distance, -1 / kScale, by_position_);
        for (int joint = 0; joint < joint_count_; ++joint) {
          addPoint(gradient, first_point, joint, by_position_[joint] / 6);
          addPoint(gradient, first_point + 1, joint, by_position_[joint] * 4 / 6);
          addPoint(gradient, first_point + 2, joint, by_position_[joint] / 6);
        }
      });
    }
  }

  // Constrains the current and voltage of every motor at the current knot.
  void addMotorLimits(double segment_time) {
    model_.inverseDynamics(knot_.kin, knot_.velocity, knot_.acceleration, knot_.effort);
    knot_.has_effort_jacobian = false;

    for (int joint = 0; joint < joint_count_; ++joint) {
      if (!model_.dofs[joint].motor) {
        continue;
      }

      const Motor& motor = *model_.dofs[joint].motor;
      const MotorPoint operating_point =
          motorPoint(motor, knot_.effort[joint], knot_.velocity[joint]);

      // The weights say how the value changes with current and with voltage.
      auto constrain_motor = [&](double value, double current_weight, double voltage_weight) {
        constrain(value, [&](Gradient& gradient) {
          addMotorGradient(gradient, joint, segment_time, current_weight, voltage_weight);
        });
      };

      if (std::isfinite(motor.max_stator_current)) {
        const double current_scale = 1 / (usableFraction() * motor.max_stator_current);
        constrain_motor(current_scale * operating_point.current - 1, current_scale, 0);
        constrain_motor(-current_scale * operating_point.current - 1, -current_scale, 0);
      }

      const double voltage_scale = 1 / (usableFraction() * motor.max_voltage);
      constrain_motor(voltage_scale * operating_point.voltage - 1, 0, voltage_scale);
      constrain_motor(-voltage_scale * operating_point.voltage - 1, 0, -voltage_scale);

      // Supply current, drawn from the battery only. Regeneration is not limited.
      if (std::isfinite(motor.max_supply_current)) {
        const double supply_scale = 1 / (usableFraction() * motor.max_supply_current);
        const double current_weight = supply_scale * operating_point.voltage / motor.bus_voltage;
        const double voltage_weight = supply_scale * operating_point.current / motor.bus_voltage;
        constrain_motor(supply_scale * operating_point.supply - 1, current_weight, voltage_weight);
      }
    }
  }

  // Gradient of current_weight * current + voltage_weight * voltage for one joint's motor.
  void addMotorGradient(Gradient& gradient, int joint, double segment_time, double current_weight,
                        double voltage_weight) {
    if (!knot_.has_effort_jacobian) {
      updateEffortJacobian();
      knot_.has_effort_jacobian = true;
    }

    const Motor& motor = *model_.dofs[joint].motor;
    const double torque_per_amp =
        motor.count * motor.torque_constant * motor.gearing * motor.efficiency;
    const double effort_weight =
        (current_weight + voltage_weight * motor.resistance) / torque_per_amp;
    by_position_ = effort_weight * effort_by_position_.row(joint).transpose();
    by_velocity_ = effort_weight * effort_by_velocity_.row(joint).transpose();
    by_velocity_[joint] += voltage_weight * motor.gearing / motor.velocity_constant;
    by_acceleration_ = effort_weight * effort_by_acceleration_.row(joint).transpose();

    // Convert to gradients of the three control points that define this knot.
    const int first_point = knot_.first_point;
    const double velocity_span = 2 * segment_time;
    const double acceleration_span = segment_time * segment_time;
    for (int j = 0; j < joint_count_; ++j) {
      const double velocity_part = by_velocity_[j] / velocity_span;
      const double acceleration_part = by_acceleration_[j] / acceleration_span;
      addPoint(gradient, first_point, j, by_position_[j] / 6 - velocity_part + acceleration_part);
      addPoint(gradient, first_point + 1, j,
               by_position_[j] * 4 / 6 - 2 * by_acceleration_[j] / acceleration_span);
      addPoint(gradient, first_point + 2, j,
               by_position_[j] / 6 + velocity_part + acceleration_part);
    }
    gradient.by_log_time -=
        by_velocity_.dot(knot_.velocity) + 2 * by_acceleration_.dot(knot_.acceleration);
  }

  // How effort at the current knot changes with position, velocity and acceleration, by finite
  // differences.
  void updateEffortJacobian() {
    constexpr double kStep = 1e-6;
    effort_by_position_.resize(joint_count_, joint_count_);
    effort_by_velocity_.resize(joint_count_, joint_count_);
    effort_by_acceleration_.resize(joint_count_, joint_count_);

    // Each position column needs new kinematics.
    Kinematics perturbed_kin;
    VecX perturbed, perturbed_effort;
    for (int j = 0; j < joint_count_; ++j) {
      perturbed = knot_.position;
      perturbed[j] += kStep;
      model_.forward(perturbed, perturbed_kin);
      model_.inverseDynamics(perturbed_kin, knot_.velocity, knot_.acceleration, perturbed_effort);
      effort_by_position_.col(j) = (perturbed_effort - knot_.effort) / kStep;
    }

    for (int j = 0; j < joint_count_; ++j) {
      perturbed = knot_.velocity;
      perturbed[j] += kStep;
      model_.inverseDynamics(knot_.kin, perturbed, knot_.acceleration, perturbed_effort);
      effort_by_velocity_.col(j) = (perturbed_effort - knot_.effort) / kStep;

      // Effort is linear in acceleration, so a step of 1 gives the exact derivative.
      perturbed = knot_.acceleration;
      perturbed[j] += 1;
      model_.inverseDynamics(knot_.kin, knot_.velocity, perturbed, perturbed_effort);
      effort_by_acceleration_.col(j) = perturbed_effort - knot_.effort;
    }
  }

  // Constraints are only met to a tolerance, so plan to slightly less than each limit.
  double usableFraction() const { return 1 - options_.limit_headroom; }

  // Adds the penalty for breaking `value <= 0`. `fill_gradient` is only called when the gradient
  // is needed. Every evaluation makes the same calls in the same order, so the n-th call always
  // uses multipliers_[n].
  template <class GradientFn>
  void constrain(double value, GradientFn&& fill_gradient) {
    const size_t index = constraint_values_.size();
    constraint_values_.push_back(value);
    if (index >= multipliers_.size()) {
      multipliers_.push_back(0);
    }

    // Inactive constraints add no cost.
    const double shifted = value + multipliers_[index] / penalty_;
    if (shifted <= 0) {
      return;
    }

    cost_ += 0.5 * penalty_ * shifted * shifted;
    if (assembling_) {
      gradient_.count = 0;
      gradient_.by_log_time = 0;
      fill_gradient(gradient_);
      accumulate(gradient_, penalty_, penalty_ * shifted);
    }
  }

  // Adds value * d(control point). Points fixed by the boundary only depend on
  // log_time.
  void addPoint(Gradient& gradient, int point, int joint, double value) const {
    if (point >= 3 && point < segments_) {
      gradient.variables[gradient.count] = (point - 3) * joint_count_ + joint;
      gradient.values[gradient.count] = value;
      ++gradient.count;
    } else {
      gradient.by_log_time += value * point_derivatives_(joint, point);
    }
  }

  // Adds a cost to the system, given its slope and curvature with respect to the scalar that the
  // gradient belongs to.
  void accumulate(const Gradient& gradient, double curvature, double slope) {
    for (int i = 0; i < gradient.count; ++i) {
      const int row = gradient.variables[i];
      const double weighted = curvature * gradient.values[i];
      if (weighted == 0) {
        continue;
      }

      for (int j = 0; j < gradient.count; ++j) {
        const int column = gradient.variables[j];
        if (column <= row) {
          system_.at(row, column) += weighted * gradient.values[j];
        }
      }
      system_.border[row] += weighted * gradient.by_log_time;
      system_.rhs[row] -= slope * gradient.values[i];
    }
    system_.corner += curvature * gradient.by_log_time * gradient.by_log_time;
    system_.rhs_corner -= slope * gradient.by_log_time;
  }

  const RobotModel& model_;
  const PlannerOptions& options_;
  const Boundary& boundary_;
  const std::vector<Limits>& limits_;
  const std::vector<double>& floors_;
  std::vector<double> margins_;  // floors plus room for motion between knots
  Clock::time_point deadline_;
  int joint_count_, segments_, variable_count_;
  bool has_motors_;

  // State of the outer loop.
  double initial_log_time_ = 0;
  double penalty_ = 10;
  std::vector<double> multipliers_;

  // Built by evaluate().
  double cost_ = 0;
  bool assembling_ = false;
  std::vector<double> constraint_values_;
  ArrowSystem system_;

  // Members rather than locals, so that the inner loop does not allocate.
  std::vector<double> damping_floor_, step_;
  MatX trial_;
  Gradient gradient_;
  Knot knot_;
  MatX point_derivatives_;  // d(control point) / d(log_time), for the points fixed by the boundary
  VecX by_position_, by_velocity_, by_acceleration_;
  MatX effort_by_position_, effort_by_velocity_, effort_by_acceleration_;
};

}  // namespace

int optimize(const RobotModel& model, const PlannerOptions& options, const Boundary& boundary,
             const std::vector<Limits>& limits, const std::vector<double>& floors,
             Clock::time_point deadline, MatX& points, double& segment_time) {
  Optimizer optimizer(model, options, boundary, limits, floors, deadline);
  optimizer.solve(points, segment_time);
  return optimizer.iterations;
}

}  // namespace swoop
