#include "swoop/internal/optimizer.hpp"

#include <algorithm>
#include <cmath>

#include "swoop/internal/banded.hpp"
#include "swoop/internal/clearance.hpp"
#include "swoop/internal/limits.hpp"

namespace swoop {
namespace {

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
        system_(variable_count_, 4 * joint_count_ - 1),
        point_derivatives_(joint_count_, segments_ + 3),
        floor_(variable_count_) {
    for (int i = 0; i < variable_count_; ++i) {
      const double range = limits_[i % joint_count_].upper - limits_[i % joint_count_].lower;
      floor_[i] = 1e-2 / (range * range);
    }
    motors_ = std::any_of(model.dofs.begin(), model.dofs.end(),
                          [](const Dof& dof) { return dof.motor.has_value(); });
  }

  int iterations = 0;

  // Improves the points and segment time in place. The caller must validate the result.
  void solve(MatX& points, double& segment_time) {
    // Optimize the logarithm, so the segment time stays positive.
    double log_time = std::log(segment_time);
    initial_log_time_ = log_time;
    penalty_ = 10;
    lambda_.clear();
    boundary_.apply(points, segment_time);

    double best_violation = kInf;
    double previous_log_time = log_time;
    double damping = 1e-4;
    int stalled = 0;
    std::vector<double> step;
    MatX trial(joint_count_, segments_ + 3);

    // Outer loop: minimize, then update the constraint multipliers.
    while (!expired()) {
      // Inner loop: up to 12 Gauss-Newton steps with fixed multipliers.
      for (int inner = 0; inner < 12 && !expired(); ++inner) {
        const double cost = evaluate(points, log_time, true);
        ++iterations;

        // Solve for the step, raising the damping until the system is positive definite.
        double log_time_step = 0;
        while (!system_.solve(damping, floor_, 1.0, step, log_time_step) && damping < 1e8) {
          damping = std::max(damping * 10, 1e-8);
        }

        // Cap the change in log_time at 0.7, and compute the cost's slope along the step.
        double alpha = std::min(1.0, 0.7 / std::max(std::abs(log_time_step), 1e-12));
        double slope = -system_.rhs_corner * log_time_step;
        for (int i = 0; i < variable_count_; ++i) {
          slope -= system_.rhs[i] * step[i];
        }

        // Line search: shorten alpha until the cost decreases enough (Armijo condition).
        double new_cost = kInf;
        bool accepted = false;
        for (int attempt = 0; attempt < 5; ++attempt) {
          trial = points;
          for (int i = 0; i < variable_count_; ++i) {
            trial(i % joint_count_, 3 + i / joint_count_) += alpha * step[i];
          }
          boundary_.apply(trial, std::exp(log_time + alpha * log_time_step));
          new_cost = evaluate(trial, log_time + alpha * log_time_step, false);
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
            break;
          }
          damping = std::max(damping * 30, 1e-4);
          continue;
        }

        // Accept the step. Lower the damping after a long step, raise it after a short one.
        points.swap(trial);
        log_time += alpha * log_time_step;
        if (alpha > 0.5) {
          damping = std::max(damping * 0.2, 1e-7);
        } else {
          damping *= 2;
        }

        // Stop when the cost falls by less than 0.03%.
        if (cost - new_cost < 3e-4 * (1 + std::abs(cost))) {
          break;
        }
      }

      evaluate(points, log_time, false);
      double violation = 0;
      for (size_t i = 0; i < raw_.size(); ++i) {
        violation = std::max(violation, raw_[i]);
        lambda_[i] = std::max(0.0, lambda_[i] + penalty_ * raw_[i]);
      }

      // Widen the margin of pairs that come too close between knots.
      const double tolerance = 0.5 * options_.limit_headroom;
      bool widened = false;
      if (violation < 0.1 && !model_.pairs.empty()) {
        // Knots are nearly clear: look between them, and where the curve cuts a
        // corner ask for correspondingly more room at the knots.
        const auto check = checkTrajectory(model_, floors_, Trajectory(points, std::exp(log_time)));
        for (size_t pair = 0; pair < floors_.size(); ++pair) {
          const double deficit = -check.pair_slack[pair] - kClearanceTolerance;
          if (deficit <= 0 || margins_[pair] > floors_[pair] + 0.1) {
            continue;
          }
          margins_[pair] += 1.2 * deficit + 5e-4;
          widened = true;
        }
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

    // Control points inside the range keep the whole curve inside it.
    for (int point = 3; point < segments_; ++point) {
      for (int joint = 0; joint < joint_count_; ++joint) {
        points(joint, point) =
            std::clamp(points(joint, point), limits_[joint].lower, limits_[joint].upper);
      }
    }
    segment_time = std::exp(log_time);
  }

 private:
  bool expired() const {
    return iterations >= options_.max_iterations || Clock::now() >= deadline_;
  }

  // Sparse gradient of one scalar with respect to the decision variables.
  struct Row {
    int indices[64];
    double values[64];
    int count = 0;
    double log_time = 0;
  };

  // Adds value * d(control point). Points fixed by the boundary only depend on
  // log_time.
  void add(Row& row, int point, int dof, double value) const {
    if (point >= 3 && point < segments_) {
      row.indices[row.count] = (point - 3) * joint_count_ + dof;
      row.values[row.count] = value;
      ++row.count;
    } else {
      row.log_time += value * point_derivatives_(dof, point);
    }
  }

  // Adds weight * row * row^T to the Hessian and -gradient * row to the right-hand side.
  void accumulate(const Row& row, double weight, double gradient) {
    for (int i = 0; i < row.count; ++i) {
      const double weighted = weight * row.values[i];
      if (weighted == 0) {
        continue;
      }
      for (int j = 0; j < row.count; ++j) {
        if (row.indices[j] <= row.indices[i]) {
          system_.at(row.indices[i], row.indices[j]) += weighted * row.values[j];
        }
      }
      system_.border[row.indices[i]] += weighted * row.log_time;
      system_.rhs[row.indices[i]] -= gradient * row.values[i];
    }
    system_.corner += weight * row.log_time * row.log_time;
    system_.rhs_corner -= gradient * row.log_time;
  }

  // Cost of a trajectory. With `assemble`, also builds the linear system for a step.
  double evaluate(const MatX& points, double log_time, bool assemble) {
    const double segment_time = std::exp(log_time);
    double cost = 0;
    if (assemble) {
      system_.clear();
      boundary_.derivative(point_derivatives_, segment_time);
    }

    // Constraint i is always the i-th call to constrain(), so lambda_[i] matches raw_[i].
    raw_.clear();
    Row row;

    // Inequality `value <= 0`; `build` fills the gradient if it is needed.
    auto constrain = [&](double value, auto&& build) {
      const size_t index = raw_.size();
      raw_.push_back(value);
      if (index >= lambda_.size()) {
        lambda_.push_back(0);
      }

      // Inactive constraints add no cost.
      const double shifted = value + lambda_[index] / penalty_;
      if (shifted <= 0) {
        return;
      }

      // Active: add the penalty, and its gradient when assembling.
      cost += 0.5 * penalty_ * shifted * shifted;
      if (assemble) {
        row.count = 0;
        row.log_time = 0;
        build(row);
        accumulate(row, penalty_, penalty_ * shifted);
      }
    };

    // Objective: duration, relative to its initial value.
    const double time_cost = std::exp(log_time - initial_log_time_);
    cost += time_cost;
    if (assemble) {
      system_.corner += time_cost;
      system_.rhs_corner -= time_cost;
    }

    // Plan to slightly less than each limit, as constraints are only met to a tolerance.
    const double use = 1 - options_.limit_headroom;
    static constexpr double kDiff[4][4] = {
        {1, 0, 0, 0}, {-1, 1, 0, 0}, {1, -2, 1, 0}, {-1, 3, -3, 1}};
    for (int joint = 0; joint < joint_count_; ++joint) {
      const Limits& limits = limits_[joint];

      // Position limits, scaled by the joint's range.
      const double range = limits.upper - limits.lower;
      for (int point = 3; point < segments_; ++point) {
        constrain((points(joint, point) - limits.upper) / range,
                  [&](Row& gradient) { add(gradient, point, joint, 1 / range); });
        constrain((limits.lower - points(joint, point)) / range,
                  [&](Row& gradient) { add(gradient, point, joint, -1 / range); });
      }

      // Bounds on the spline's own velocity/acceleration/jerk control values,
      // which bound the curve between knots as well as at them.
      auto derivative_limit = [&](int order, double limit, int first, int last) {
        if (!std::isfinite(limit)) {
          return;
        }

        // Constrain ratio = derivative / limit to [-1, 1].
        const double scale = 1 / (use * limit * std::pow(segment_time, order));
        for (int i = first; i <= last; ++i) {
          double ratio = 0;
          for (int term = 0; term <= order; ++term) {
            ratio += kDiff[order][term] * points(joint, i + term);
          }
          ratio *= scale;
          for (const double sign : {1.0, -1.0}) {
            constrain(sign * ratio - 1, [&](Row& gradient) {
              for (int term = 0; term <= order; ++term) {
                add(gradient, i + term, joint, sign * scale * kDiff[order][term]);
              }
              gradient.log_time -= sign * order * ratio;
            });
          }
        }
      };
      derivative_limit(1, limits.velocity, 2, segments_ - 1);
      derivative_limit(2, limits.acceleration, 1, segments_ - 1);
      derivative_limit(3, limits.jerk, 0, segments_ - 1);

      // Smoothness cost on jerk.
      const double scale = 1 / (limits.acceleration * segment_time * segment_time);
      for (int i = 0; i < segments_; ++i) {
        double ratio = 0;
        for (int term = 0; term < 4; ++term) {
          ratio += kDiff[3][term] * points(joint, i + term);
        }
        ratio *= scale;
        cost += 0.5 * options_.smoothness * ratio * ratio;
        if (assemble) {
          row.count = 0;
          row.log_time = -2 * ratio;
          for (int term = 0; term < 4; ++term) {
            add(row, i + term, joint, scale * kDiff[3][term]);
          }
          accumulate(row, options_.smoothness, options_.smoothness * ratio);
        }
      }
    }

    // Collision and motor constraints, evaluated at every knot.
    if (!motors_ && model_.pairs.empty()) {
      return cost;
    }
    VecX position(joint_count_), velocity(joint_count_), acceleration(joint_count_),
        effort(joint_count_), distance_gradient(joint_count_), position_gradient(joint_count_),
        velocity_gradient(joint_count_), acceleration_gradient(joint_count_);
    Kinematics kin;
    for (int i = 1; i < segments_; ++i) {  // spline knots
      position = (points.col(i) + 4 * points.col(i + 1) + points.col(i + 2)) / 6;
      model_.forward(position, kin);

      // Collision constraints: distance >= margin for every pair.
      for (int pair = 0; pair < static_cast<int>(model_.pairs.size()); ++pair) {
        constexpr double kScale = 0.05;  // metres of violation comparable to 100% of a limit
        const Distance dist = model_.pairDistance(pair, kin, margins_[pair] + kScale);
        constrain((margins_[pair] - dist.value) / kScale, [&](Row& gradient) {
          distance_gradient.setZero();
          model_.addDistanceGradient(pair, kin, dist, -1 / kScale, distance_gradient);
          for (int joint = 0; joint < joint_count_; ++joint) {
            add(gradient, i, joint, distance_gradient[joint] / 6);
            add(gradient, i + 1, joint, distance_gradient[joint] * 4 / 6);
            add(gradient, i + 2, joint, distance_gradient[joint] / 6);
          }
        });
      }

      if (!motors_) {
        continue;
      }

      velocity = (points.col(i + 2) - points.col(i)) / (2 * segment_time);
      acceleration = (points.col(i + 2) - 2 * points.col(i + 1) + points.col(i)) /
                     (segment_time * segment_time);
      model_.inverseDynamics(kin, velocity, acceleration, effort);

      // Compute the effort Jacobian only when a motor constraint is active.
      bool have_jacobian = false;
      for (int joint = 0; joint < joint_count_; ++joint) {
        if (!model_.dofs[joint].motor) {
          continue;
        }

        const Motor& motor = *model_.dofs[joint].motor;
        const MotorPoint operating_point = motorPoint(motor, effort[joint], velocity[joint]);

        // d(value) = current_weight * d(current) + voltage_weight * d(voltage)
        auto build = [&](double current_weight, double voltage_weight) {
          return [&, current_weight, voltage_weight](Row& gradient) {
            if (!have_jacobian) {
              effortJacobian(position, velocity, acceleration, effort);
              have_jacobian = true;
            }

            const double torque_per_amp =
                motor.count * motor.torque_constant * motor.gearing * motor.efficiency;
            const double effort_weight =
                (current_weight + voltage_weight * motor.resistance) / torque_per_amp;
            position_gradient = effort_weight * effort_by_position_.row(joint).transpose();
            velocity_gradient = effort_weight * effort_by_velocity_.row(joint).transpose();
            velocity_gradient[joint] += voltage_weight * motor.gearing / motor.velocity_constant;
            acceleration_gradient = effort_weight * effort_by_acceleration_.row(joint).transpose();

            // Convert to gradients of the three control points that define this knot.
            for (int j = 0; j < joint_count_; ++j) {
              add(gradient, i, j,
                  position_gradient[j] / 6 - velocity_gradient[j] / (2 * segment_time) +
                      acceleration_gradient[j] / (segment_time * segment_time));
              add(gradient, i + 1, j,
                  position_gradient[j] * 4 / 6 -
                      2 * acceleration_gradient[j] / (segment_time * segment_time));
              add(gradient, i + 2, j,
                  position_gradient[j] / 6 + velocity_gradient[j] / (2 * segment_time) +
                      acceleration_gradient[j] / (segment_time * segment_time));
            }
            gradient.log_time -=
                velocity_gradient.dot(velocity) + 2 * acceleration_gradient.dot(acceleration);
          };
        };

        if (std::isfinite(motor.max_stator_current)) {
          const double current_scale = 1 / (use * motor.max_stator_current);
          constrain(current_scale * operating_point.current - 1, build(current_scale, 0));
          constrain(-current_scale * operating_point.current - 1, build(-current_scale, 0));
        }

        const double voltage_scale = 1 / (use * motor.max_voltage);
        constrain(voltage_scale * operating_point.voltage - 1, build(0, voltage_scale));
        constrain(-voltage_scale * operating_point.voltage - 1, build(0, -voltage_scale));

        // Supply current, drawn from the battery only. Regeneration is not limited.
        if (std::isfinite(motor.max_supply_current)) {
          const double supply_scale = 1 / (use * motor.max_supply_current);
          const double current_weight = supply_scale * operating_point.voltage / motor.bus_voltage;
          const double voltage_weight = supply_scale * operating_point.current / motor.bus_voltage;
          constrain(supply_scale * operating_point.supply - 1,
                    build(current_weight, voltage_weight));
        }
      }
    }
    return cost;
  }

  // How effort changes with position, velocity and acceleration, by finite differences.
  void effortJacobian(const VecX& position, const VecX& velocity, const VecX& acceleration,
                      const VecX& effort) {
    constexpr double kStep = 1e-6;
    effort_by_position_.resize(joint_count_, joint_count_);
    effort_by_velocity_.resize(joint_count_, joint_count_);
    effort_by_acceleration_.resize(joint_count_, joint_count_);

    // d(effort)/d(position). Each column needs new kinematics.
    Kinematics kin;
    VecX perturbed, perturbed_effort;
    for (int j = 0; j < joint_count_; ++j) {
      perturbed = position;
      perturbed[j] += kStep;
      model_.forward(perturbed, kin);
      model_.inverseDynamics(kin, velocity, acceleration, perturbed_effort);
      effort_by_position_.col(j) = (perturbed_effort - effort) / kStep;
    }

    // d(effort)/d(velocity), with the kinematics at `position`.
    model_.forward(position, kin);
    for (int j = 0; j < joint_count_; ++j) {
      perturbed = velocity;
      perturbed[j] += kStep;
      model_.inverseDynamics(kin, perturbed, acceleration, perturbed_effort);
      effort_by_velocity_.col(j) = (perturbed_effort - effort) / kStep;

      // d(effort)/d(acceleration).
      perturbed = acceleration;
      perturbed[j] += 1;  // effort is linear in acceleration
      model_.inverseDynamics(kin, velocity, perturbed, perturbed_effort);
      effort_by_acceleration_.col(j) = perturbed_effort - effort;
    }
  }

  const RobotModel& model_;
  const PlannerOptions& options_;
  const Boundary& boundary_;
  const std::vector<Limits>& limits_;
  const std::vector<double>& floors_;
  std::vector<double> margins_;  // floors plus room for motion between knots
  Clock::time_point deadline_;

  int joint_count_, segments_, variable_count_;
  bool motors_ = false;

  ArrowSystem system_;
  MatX point_derivatives_, effort_by_position_, effort_by_velocity_, effort_by_acceleration_;

  std::vector<double> floor_, lambda_, raw_;
  double penalty_ = 10;
  double initial_log_time_ = 0;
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
