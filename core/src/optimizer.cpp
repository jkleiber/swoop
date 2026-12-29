#include "swoop/internal/optimizer.hpp"

#include <algorithm>
#include <cmath>

#include "swoop/internal/banded.hpp"
#include "swoop/internal/clearance.hpp"
#include "swoop/internal/limits.hpp"

namespace swoop {
namespace {

// Augmented-Lagrangian Gauss-Newton over the free control points and u = log(h).
class Optimizer {
 public:
  Optimizer(const RobotModel& model, const PlannerOptions& opt, const Boundary& boundary,
            const std::vector<Limits>& limits, const std::vector<double>& floors,
            Clock::time_point deadline)
      : model_(model),
        opt_(opt),
        bc_(boundary),
        limits_(limits),
        floors_(floors),
        margins_(floors),
        deadline_(deadline),
        n_(model.numDofs()),
        S_(opt.segments),
        nv_(n_ * (S_ - 3)),
        sys_(nv_, 4 * n_ - 1),
        dc_(n_, S_ + 3),
        floor_(nv_) {
    for (int i = 0; i < nv_; ++i) {
      const double a = limits_[i % n_].upper - limits_[i % n_].lower;
      floor_[i] = 1e-2 / (a * a);
    }
    motors_ = std::any_of(model.dofs.begin(), model.dofs.end(),
                          [](const Dof& d) { return d.motor.has_value(); });
  }

  int iterations = 0;

  // Improves (c, h) in place. The caller must validate the result.
  void solve(MatX& c, double& h) {
    // Optimize u = log(h), so h stays positive.
    double u = std::log(h);
    u_ref_ = u;
    mu_ = 10;
    lambda_.clear();
    bc_.apply(c, h);

    double best_violation = kInf;
    double prev_u = u;
    double damping = 1e-4;
    int stalled = 0;
    std::vector<double> step;
    MatX trial(n_, S_ + 3);

    // Outer loop: minimize, then update the constraint multipliers.
    while (!expired()) {
      // Inner loop: up to 12 Gauss-Newton steps with fixed multipliers.
      for (int inner = 0; inner < 12 && !expired(); ++inner) {
        const double f = evaluate(c, u, true);
        ++iterations;

        // Solve for the step, raising the damping until the system is positive definite.
        double du = 0;
        while (!sys_.solve(damping, floor_, 1.0, step, du) && damping < 1e8) {
          damping = std::max(damping * 10, 1e-8);
        }

        // Cap the change in u at 0.7, and compute the cost's slope along the step.
        double alpha = std::min(1.0, 0.7 / std::max(std::abs(du), 1e-12));
        double slope = -sys_.rhs_corner * du;
        for (int i = 0; i < nv_; ++i) {
          slope -= sys_.rhs[i] * step[i];
        }

        // Line search: shorten alpha until the cost decreases enough (Armijo condition).
        double f_new = kInf;
        bool ok = false;
        for (int ls = 0; ls < 5; ++ls) {
          trial = c;
          for (int i = 0; i < nv_; ++i) {
            trial(i % n_, 3 + i / n_) += alpha * step[i];
          }
          bc_.apply(trial, std::exp(u + alpha * du));
          f_new = evaluate(trial, u + alpha * du, false);
          if (f_new <= f + 1e-4 * alpha * slope) {
            ok = true;
            break;
          }

          // Minimizer of the parabola through f, slope and f_new.
          const double q = -slope * alpha * alpha / (2 * (f_new - f - slope * alpha));
          alpha = std::clamp(q, 0.1 * alpha, 0.6 * alpha);
        }

        // Line search failed: raise the damping and solve again.
        if (!ok) {
          if (damping > 1e3) {
            break;
          }
          damping = std::max(damping * 30, 1e-4);
          continue;
        }

        // Accept the step. Lower the damping after a long step, raise it after a short one.
        c.swap(trial);
        u += alpha * du;
        if (alpha > 0.5) {
          damping = std::max(damping * 0.2, 1e-7);
        } else {
          damping *= 2;
        }

        // Stop when the cost falls by less than 0.03%.
        if (f - f_new < 3e-4 * (1 + std::abs(f))) {
          break;
        }
      }

      evaluate(c, u, false);
      double violation = 0;
      for (size_t i = 0; i < raw_.size(); ++i) {
        violation = std::max(violation, raw_[i]);
        lambda_[i] = std::max(0.0, lambda_[i] + mu_ * raw_[i]);
      }

      // Widen the margin of pairs that come too close between knots.
      const double tolerance = 0.5 * opt_.limit_headroom;
      bool widened = false;
      if (violation < 0.1 && !model_.pairs.empty()) {
        // Knots are nearly clear: look between them, and where the curve cuts a
        // corner ask for correspondingly more room at the knots.
        const auto check = checkTrajectory(model_, floors_, Trajectory(c, std::exp(u)));
        for (size_t p = 0; p < floors_.size(); ++p) {
          const double deficit = -check.pair_slack[p] - kClearanceTolerance;
          if (deficit <= 0 || margins_[p] > floors_[p] + 0.1) {
            continue;
          }
          margins_[p] += 1.2 * deficit + 5e-4;
          widened = true;
        }
      }

      // Converged: constraints hold and u changed by less than 0.003.
      if (!widened && violation < tolerance && std::abs(u - prev_u) < 3e-3) {
        break;
      }

      // Violation fell by less than 60%: raise the penalty weight.
      if (violation > 0.4 * best_violation) {
        mu_ = std::min(mu_ * 4, 1e4);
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
      prev_u = u;
    }

    // Control points inside the range keep the whole curve inside it.
    for (int p = 3; p < S_; ++p) {
      for (int d = 0; d < n_; ++d) {
        c(d, p) = std::clamp(c(d, p), limits_[d].lower, limits_[d].upper);
      }
    }
    h = std::exp(u);
  }

 private:
  bool expired() const {
    return iterations >= opt_.max_iterations || Clock::now() >= deadline_;
  }

  // Sparse gradient of one scalar with respect to the decision variables.
  struct Row {
    int idx[64];
    double val[64];
    int count = 0;
    double u = 0;
  };

  // Adds value * d(control point). Points fixed by the boundary only depend on u.
  void add(Row& row, int point, int dof, double value) const {
    if (point >= 3 && point < S_) {
      row.idx[row.count] = (point - 3) * n_ + dof;
      row.val[row.count] = value;
      ++row.count;
    } else {
      row.u += value * dc_(dof, point);
    }
  }

  // Adds weight * g g^T to the Hessian and -gradient * g to the right-hand side.
  void accumulate(const Row& r, double weight, double gradient) {
    for (int a = 0; a < r.count; ++a) {
      const double wa = weight * r.val[a];
      if (wa == 0) {
        continue;
      }
      for (int b = 0; b < r.count; ++b) {
        if (r.idx[b] <= r.idx[a]) {
          sys_.at(r.idx[a], r.idx[b]) += wa * r.val[b];
        }
      }
      sys_.border[r.idx[a]] += wa * r.u;
      sys_.rhs[r.idx[a]] -= gradient * r.val[a];
    }
    sys_.corner += weight * r.u * r.u;
    sys_.rhs_corner -= gradient * r.u;
  }

  // Cost of a trajectory. With `assemble`, also builds the linear system for a step.
  double evaluate(const MatX& c, double u, bool assemble) {
    const double h = std::exp(u);
    double f = 0;
    if (assemble) {
      sys_.clear();
      bc_.derivative(dc_, h);
    }

    // Constraint i is always the i-th call to constrain(), so lambda_[i] matches raw_[i].
    raw_.clear();
    Row row;

    // Inequality `value <= 0`; `build` fills the gradient if it is needed.
    auto constrain = [&](double value, auto&& build) {
      const size_t i = raw_.size();
      raw_.push_back(value);
      if (i >= lambda_.size()) {
        lambda_.push_back(0);
      }

      // Inactive constraints add no cost.
      const double s = value + lambda_[i] / mu_;
      if (s <= 0) {
        return;
      }

      // Active: add the penalty, and its gradient when assembling.
      f += 0.5 * mu_ * s * s;
      if (assemble) {
        row.count = 0;
        row.u = 0;
        build(row);
        accumulate(row, mu_, mu_ * s);
      }
    };

    // Objective: duration, relative to its initial value.
    const double time_cost = std::exp(u - u_ref_);
    f += time_cost;
    if (assemble) {
      sys_.corner += time_cost;
      sys_.rhs_corner -= time_cost;
    }

    // Plan to slightly less than each limit, as constraints are only met to a tolerance.
    const double use = 1 - opt_.limit_headroom;
    static constexpr double kDiff[4][4] = {{1, 0, 0, 0}, {-1, 1, 0, 0}, {1, -2, 1, 0}, {-1, 3, -3, 1}};
    for (int d = 0; d < n_; ++d) {
      const Limits& l = limits_[d];

      // Position limits, scaled by the joint's range.
      const double range = l.upper - l.lower;
      for (int p = 3; p < S_; ++p) {
        constrain((c(d, p) - l.upper) / range, [&](Row& r) { add(r, p, d, 1 / range); });
        constrain((l.lower - c(d, p)) / range, [&](Row& r) { add(r, p, d, -1 / range); });
      }

      // Bounds on the spline's own velocity/acceleration/jerk control values,
      // which bound the curve between knots as well as at them.
      auto derivativeLimit = [&](int order, double limit, int first, int last) {
        if (!std::isfinite(limit)) {
          return;
        }

        // Constrain x = derivative / limit to [-1, 1].
        const double k = 1 / (use * limit * std::pow(h, order));
        for (int i = first; i <= last; ++i) {
          double x = 0;
          for (int m = 0; m <= order; ++m) {
            x += kDiff[order][m] * c(d, i + m);
          }
          x *= k;
          for (const double sign : {1.0, -1.0}) {
            constrain(sign * x - 1, [&](Row& r) {
              for (int m = 0; m <= order; ++m) {
                add(r, i + m, d, sign * k * kDiff[order][m]);
              }
              r.u -= sign * order * x;
            });
          }
        }
      };
      derivativeLimit(1, l.velocity, 2, S_ - 1);
      derivativeLimit(2, l.acceleration, 1, S_ - 1);
      derivativeLimit(3, l.jerk, 0, S_ - 1);

      // Smoothness cost on jerk.
      const double k = 1 / (l.acceleration * h * h);
      for (int i = 0; i < S_; ++i) {
        double x = 0;
        for (int m = 0; m < 4; ++m) {
          x += kDiff[3][m] * c(d, i + m);
        }
        x *= k;
        f += 0.5 * opt_.smoothness * x * x;
        if (assemble) {
          row.count = 0;
          row.u = -2 * x;
          for (int m = 0; m < 4; ++m) {
            add(row, i + m, d, k * kDiff[3][m]);
          }
          accumulate(row, opt_.smoothness, opt_.smoothness * x);
        }
      }
    }

    // Collision and motor constraints, evaluated at every knot.
    if (!motors_ && model_.pairs.empty()) {
      return f;
    }
    VecX q(n_), qd(n_), qdd(n_), effort(n_), grad(n_), gq(n_), gv(n_), ga(n_);
    Kinematics kin;
    for (int i = 1; i < S_; ++i) {  // spline knots
      q = (c.col(i) + 4 * c.col(i + 1) + c.col(i + 2)) / 6;
      model_.forward(q, kin);

      // Collision constraints: distance >= margin for every pair.
      for (int p = 0; p < static_cast<int>(model_.pairs.size()); ++p) {
        constexpr double kScale = 0.05;  // metres of violation comparable to 100% of a limit
        const Distance dist = model_.pairDistance(p, kin, margins_[p] + kScale);
        constrain((margins_[p] - dist.value) / kScale, [&](Row& r) {
          grad.setZero();
          model_.addDistanceGradient(p, kin, dist, -1 / kScale, grad);
          for (int d = 0; d < n_; ++d) {
            add(r, i, d, grad[d] / 6);
            add(r, i + 1, d, grad[d] * 4 / 6);
            add(r, i + 2, d, grad[d] / 6);
          }
        });
      }

      if (!motors_) {
        continue;
      }

      qd = (c.col(i + 2) - c.col(i)) / (2 * h);
      qdd = (c.col(i + 2) - 2 * c.col(i + 1) + c.col(i)) / (h * h);
      model_.inverseDynamics(kin, qd, qdd, effort);

      // Compute the effort Jacobian only when a motor constraint is active.
      bool have_jacobian = false;
      for (int d = 0; d < n_; ++d) {
        if (!model_.dofs[d].motor) {
          continue;
        }

        const Motor& m = *model_.dofs[d].motor;
        const MotorPoint mp = motorPoint(m, effort[d], qd[d]);

        // d(value) = di * d(current) + dv * d(voltage)
        auto build = [&](double di, double dv) {
          return [&, di, dv](Row& r) {
            if (!have_jacobian) {
              effortJacobian(q, qd, qdd, effort);
              have_jacobian = true;
            }

            // Gradient with respect to position (gq), velocity (gv) and acceleration (ga).
            const double torque_per_amp = m.count * m.kt * m.gearing * m.efficiency;
            const double t = (di + dv * m.resistance) / torque_per_amp;
            gq = t * dq_.row(d).transpose();
            gv = t * dv_.row(d).transpose();
            gv[d] += dv * m.gearing / m.kv;
            ga = t * da_.row(d).transpose();

            // Convert to gradients of the three control points that define this knot.
            for (int j = 0; j < n_; ++j) {
              add(r, i, j, gq[j] / 6 - gv[j] / (2 * h) + ga[j] / (h * h));
              add(r, i + 1, j, gq[j] * 4 / 6 - 2 * ga[j] / (h * h));
              add(r, i + 2, j, gq[j] / 6 + gv[j] / (2 * h) + ga[j] / (h * h));
            }
            r.u -= gv.dot(qd) + 2 * ga.dot(qdd);
          };
        };

        if (std::isfinite(m.max_stator_current)) {
          const double k = 1 / (use * m.max_stator_current);
          constrain(k * mp.current - 1, build(k, 0));
          constrain(-k * mp.current - 1, build(-k, 0));
        }

        const double k = 1 / (use * m.max_voltage);
        constrain(k * mp.voltage - 1, build(0, k));
        constrain(-k * mp.voltage - 1, build(0, -k));

        // Supply current, drawn from the battery only. Regeneration is not limited.
        if (std::isfinite(m.max_supply_current)) {
          const double s = 1 / (use * m.max_supply_current);
          const double di = s * mp.voltage / m.bus_voltage;
          const double dv = s * mp.current / m.bus_voltage;
          constrain(s * mp.supply - 1, build(di, dv));
        }
      }
    }
    return f;
  }

  // How effort changes with position, velocity and acceleration, by finite differences.
  void effortJacobian(const VecX& q, const VecX& qd, const VecX& qdd, const VecX& effort) {
    constexpr double eps = 1e-6;
    dq_.resize(n_, n_);
    dv_.resize(n_, n_);
    da_.resize(n_, n_);

    // d(effort)/d(position). Each column needs new kinematics.
    Kinematics kin;
    VecX x, out;
    for (int j = 0; j < n_; ++j) {
      x = q;
      x[j] += eps;
      model_.forward(x, kin);
      model_.inverseDynamics(kin, qd, qdd, out);
      dq_.col(j) = (out - effort) / eps;
    }

    // d(effort)/d(velocity), with the kinematics at q.
    model_.forward(q, kin);
    for (int j = 0; j < n_; ++j) {
      x = qd;
      x[j] += eps;
      model_.inverseDynamics(kin, x, qdd, out);
      dv_.col(j) = (out - effort) / eps;

      // d(effort)/d(acceleration).
      x = qdd;
      x[j] += 1;  // effort is linear in acceleration
      model_.inverseDynamics(kin, qd, x, out);
      da_.col(j) = out - effort;
    }
  }

  const RobotModel& model_;
  const PlannerOptions& opt_;
  const Boundary& bc_;
  const std::vector<Limits>& limits_;
  const std::vector<double>& floors_;
  std::vector<double> margins_;  // floors plus room for motion between knots
  Clock::time_point deadline_;

  int n_, S_, nv_;
  bool motors_ = false;

  ArrowSystem sys_;
  MatX dc_, dq_, dv_, da_;

  std::vector<double> floor_, lambda_, raw_;
  double mu_ = 10;
  double u_ref_ = 0;
};

}  // namespace

int optimize(const RobotModel& model, const PlannerOptions& options, const Boundary& boundary,
             const std::vector<Limits>& limits, const std::vector<double>& floors,
             Clock::time_point deadline, MatX& c, double& h) {
  Optimizer optimizer(model, options, boundary, limits, floors, deadline);
  optimizer.solve(c, h);
  return optimizer.iterations;
}

}  // namespace swoop
