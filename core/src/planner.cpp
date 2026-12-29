#include "trajopt/planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <stdexcept>

#include "banded.hpp"

namespace trajopt {
namespace {

using Clock = std::chrono::steady_clock;

constexpr double kLimitTolerance = 1e-3;      // relative, when validating limits
constexpr double kPositionTolerance = 1e-6;   // rad or m
constexpr double kClearanceTolerance = 1e-4;  // m

// Largest unchecked motion when a pair sits right at its floor. Kept well below
// the floor itself, so passing the check always rules out contact.
double resolution(double floor) { return std::clamp(floor / 4, kClearanceTolerance, 2e-3); }

struct MotorPoint {
  double current, voltage, supply;
};
MotorPoint motorPoint(const Motor& m, double effort, double velocity) {
  const double current = effort / (m.count * m.kt * m.gearing * m.efficiency);
  const double voltage = current * m.resistance + velocity * m.gearing / m.kv;
  return {current, voltage, voltage * current / m.bus_voltage};
}

struct ClearanceResult {
  bool clear = true;
  int pair = -1;  // closest pair relative to its floor
  double distance = kInf;
  double time = 0;
  double slack = kInf;  // distance - floor at that point
  std::vector<double> pair_slack;
};

// Continuous collision check by conservative advancement: `position(t, q)` moves
// with |qdot| <= rate elementwise, so a pair with slack s cannot drop to its
// floor for at least s / (rate . pairRate) seconds.
template <class PositionFn>
ClearanceResult checkClearance(const RobotModel& model, const std::vector<double>& floors,
                               const VecX& rate, double duration, PositionFn&& position,
                               bool stop_early, double min_resolution = 0) {
  ClearanceResult out;
  if (model.pairs.empty()) {
    return out;
  }

  // speed: upper bound on each pair's closing speed. next: time of its next check.
  const int n = static_cast<int>(model.pairs.size());
  out.pair_slack.assign(n, kInf);
  std::vector<double> speed(n), next(n, 0.0);
  for (int i = 0; i < n; ++i) {
    speed[i] = model.pairRate(i).dot(rate);
  }

  Kinematics kin;
  VecX q(model.numDofs());
  double t = 0;

  while (true) {
    position(t, q);
    model.forward(q, kin);
    double t_next = kInf;
    for (int i = 0; i < n; ++i) {
      if (next[i] <= t || t >= duration) {
        const double d = model.pairDistance(i, kin, floors[i] + 0.05).value;
        const double slack = d - floors[i];
        out.pair_slack[i] = std::min(out.pair_slack[i], slack);
        if (slack < out.slack) {
          out.slack = slack;
          out.pair = i;
          out.distance = d;
          out.time = t;
        }

        if (slack < -kClearanceTolerance) {
          out.clear = false;
          if (stop_early) {
            return out;
          }
        }

        // Schedule the next check for when the pair could have closed its slack.
        if (speed[i] > 0) {
          const double safe_motion = std::max({slack, resolution(floors[i]), min_resolution});
          next[i] = t + safe_motion / speed[i];
        } else {
          next[i] = kInf;
        }
      }
      t_next = std::min(t_next, next[i]);
    }

    // Jump to the earliest scheduled check, or to the end of the motion.
    if (t >= duration) {
      break;
    }
    t = std::min(t_next, duration);
  }
  return out;
}

// Quick check for search only: may miss grazing contact of up to ~5 mm.
ClearanceResult checkLine(const RobotModel& model, const std::vector<double>& floors,
                          const VecX& a, const VecX& b) {
  const VecX delta = b - a;
  return checkClearance(
      model, floors, delta.cwiseAbs(), 1.0, [&](double t, VecX& q) { q = a + t * delta; }, true,
      /*min_resolution=*/0.01);
}

ClearanceResult checkTrajectory(const RobotModel& model, const std::vector<double>& floors,
                                const Trajectory& traj) {
  // The velocity spline lies in the hull of its control values.
  const MatX& c = traj.controlPoints();
  const MatX steps = c.rightCols(c.cols() - 1) - c.leftCols(c.cols() - 1);
  const VecX largest_step = steps.cwiseAbs().rowwise().maxCoeff();
  const VecX rate = largest_step / std::max(traj.dt(), 1e-12);
  return checkClearance(
      model, floors, rate, traj.duration(),
      [&](double t, VecX& q) { q = traj.sample(t).position; }, false);
}

Validation validateLimits(const RobotModel& model, const Trajectory& traj) {
  const int n = model.numDofs();

  Validation v;
  v.position_violation = VecX::Zero(n);
  v.velocity = VecX::Zero(n);
  v.acceleration = VecX::Zero(n);
  v.jerk = VecX::Zero(n);
  v.voltage = VecX::Zero(n);
  v.stator_current = VecX::Zero(n);
  v.supply_current = VecX::Zero(n);

  // Sample the motion between knots as well as at them.
  Kinematics kin;
  VecX effort;
  constexpr int kSub = 4;
  const bool motors = std::any_of(model.dofs.begin(), model.dofs.end(),
                                  [](const Dof& d) { return d.motor.has_value(); });
  const double h = traj.dt();
  for (int k = 0; k <= traj.segments() * kSub; ++k) {
    const State s = traj.sample(k * h / kSub);
    if (motors) {
      model.forward(s.position, kin);
      model.inverseDynamics(kin, s.velocity, s.acceleration, effort);
    }

    for (int d = 0; d < n; ++d) {
      const Limits& l = model.dofs[d].limits;

      const double q = s.position[d];
      v.position_violation[d] = std::max({v.position_violation[d], l.lower - q, q - l.upper});
      v.velocity[d] = std::max(v.velocity[d], std::abs(s.velocity[d]) / l.velocity);
      v.acceleration[d] = std::max(v.acceleration[d], std::abs(s.acceleration[d]) / l.acceleration);

      if (const auto& m = model.dofs[d].motor) {
        const MotorPoint p = motorPoint(*m, effort[d], s.velocity[d]);

        // Ratios to the limits, so 1 means at the limit.
        const double voltage = std::abs(p.voltage) / m->max_voltage;
        const double stator = std::abs(p.current) / m->max_stator_current;
        const double supply = p.supply / m->max_supply_current;
        v.voltage[d] = std::max(v.voltage[d], voltage);
        v.stator_current[d] = std::max(v.stator_current[d], stator);
        v.supply_current[d] = std::max(v.supply_current[d], supply);
      }
    }
  }

  // Jerk is constant within a segment, so it needs no sampling.
  const MatX& c = traj.controlPoints();
  if (h > 0) {
    for (int i = 0; i < traj.segments(); ++i) {
      for (int d = 0; d < n; ++d) {
        const double third_difference = c(d, i + 3) - 3 * c(d, i + 2) + 3 * c(d, i + 1) - c(d, i);
        const double jerk = third_difference / (h * h * h);
        v.jerk[d] = std::max(v.jerk[d], std::abs(jerk) / model.dofs[d].limits.jerk);
      }
    }
  }

  // Sets the message for the first ratio above 1. Later calls do nothing.
  v.within_limits = true;
  auto check = [&](const VecX& ratio, const char* what) {
    int d;
    const double r = ratio.maxCoeff(&d);
    if (r <= 1 + kLimitTolerance || !v.within_limits) {
      return;
    }
    v.within_limits = false;
    const int percentage = static_cast<int>(std::lround(100 * r));
    v.message = model.dofs[d].name + " exceeds its " + what + " limit (" + std::to_string(percentage) + "%)";
  };
  int d;
  if (v.position_violation.maxCoeff(&d) > kPositionTolerance) {
    v.within_limits = false;
    v.message = model.dofs[d].name + " leaves its position range";
  }

  check(v.velocity, "velocity");
  check(v.acceleration, "acceleration");
  check(v.jerk, "jerk");
  check(v.voltage, "voltage");
  check(v.stator_current, "stator current");
  check(v.supply_current, "supply current");
  return v;
}

void recordClearance(const RobotModel& model, const ClearanceResult& c, Validation& v) {
  v.collision_free = c.clear;
  v.min_distance = c.distance;
  v.closest_pair = c.pair;
  if (!c.clear && v.message.empty()) {
    v.message = "clearance between " + model.pairName(c.pair) + " is too small at t = " +
                std::to_string(c.time) + " s";
  }
}

// Fixed boundary state. Three control points at each end are determined by it.
struct Boundary {
  VecX q0, v0, a0, q1, v1;

  // Sets the first and last three control points for segment duration h.
  void apply(MatX& c, double h) const {
    const int S = static_cast<int>(c.cols()) - 3;
    c.col(0) = q0 - h * v0 + h * h / 3 * a0;
    c.col(1) = q0 - h * h / 6 * a0;
    c.col(2) = q0 + h * v0 + h * h / 3 * a0;
    c.col(S) = q1 - h * v1;
    c.col(S + 1) = q1;
    c.col(S + 2) = q1 + h * v1;
  }

  // d(control point)/d(log h) for the fixed points.
  void derivative(MatX& dc, double h) const {
    const int S = static_cast<int>(dc.cols()) - 3;
    dc.setZero();
    dc.col(0) = -h * v0 + 2 * h * h / 3 * a0;
    dc.col(1) = -h * h / 3 * a0;
    dc.col(2) = h * v0 + 2 * h * h / 3 * a0;
    dc.col(S) = -h * v1;
    dc.col(S + 2) = h * v1;
  }
};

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

// RRT-Connect in joint space, measured in time at full speed. Returns a
// shortcut waypoint path, or empty.
std::vector<VecX> findPath(const RobotModel& model, const std::vector<Limits>& limits,
                           const std::vector<double>& floors, const VecX& start, const VecX& goal,
                           std::mt19937& rng, Clock::time_point deadline) {
  // metric(): travel time of the slowest joint at full speed. Steps cover 15% of the longest range.
  const int n = model.numDofs();
  VecX speed(n);
  double extent = 0;
  for (int d = 0; d < n; ++d) {
    speed[d] = limits[d].velocity;
    extent = std::max(extent, (limits[d].upper - limits[d].lower) / speed[d]);
  }
  const double max_step = 0.15 * extent;
  auto metric = [&](const VecX& a, const VecX& b) {
    return ((a - b).array() / speed.array()).abs().maxCoeff();
  };

  // trees[0] grows from the start, trees[1] from the goal.
  struct Tree {
    std::vector<VecX> q;
    std::vector<int> parent;
  };
  Tree trees[2] = {{{start}, {-1}}, {{goal}, {-1}}};

  // The result of trying to grow a tree towards a target.
  enum class Growth {
    Blocked,
    Advanced,
    Reached,
  };
  auto extend = [&](Tree& t, const VecX& target) {
    int near = 0;
    double best = kInf;
    for (int i = 0; i < static_cast<int>(t.q.size()); ++i) {
      const double m = metric(t.q[i], target);
      if (m < best) {
        best = m;
        near = i;
      }
    }

    // q is the target if it is within one step, else one step towards it.
    const bool reach = best <= max_step;
    VecX q = target;
    if (!reach) {
      q = t.q[near] + (target - t.q[near]) * (max_step / best);
    }

    if (!checkLine(model, floors, t.q[near], q).clear) {
      return Growth::Blocked;
    }

    t.q.push_back(q);
    t.parent.push_back(near);
    return reach ? Growth::Reached : Growth::Advanced;
  };

  // Alternate the trees: extend one towards a random pose, then connect the other to it.
  std::uniform_real_distribution<double> unit(0, 1);
  std::vector<VecX> path;
  for (int iter = 0; iter < 5000 && Clock::now() < deadline && path.empty(); ++iter) {
    Tree& a = trees[iter % 2];
    Tree& b = trees[1 - iter % 2];

    VecX sample(n);
    for (int d = 0; d < n; ++d) {
      sample[d] = limits[d].lower + unit(rng) * (limits[d].upper - limits[d].lower);
    }
    if (extend(a, sample) == Growth::Blocked) {
      continue;
    }

    // Extend tree b towards a's new point until it arrives or is blocked.
    const VecX target = a.q.back();
    Growth growth = extend(b, target);
    while (growth == Growth::Advanced) {
      growth = extend(b, target);
    }
    if (growth == Growth::Blocked) {
      continue;
    }

    // The trees met. trace() lists the points from node i back to the root.
    auto trace = [](const Tree& t, int i) {
      std::vector<VecX> out;
      while (i >= 0) {
        out.push_back(t.q[i]);
        i = t.parent[i];
      }
      return out;
    };

    // Join start -> meeting point -> goal, without repeating the meeting point.
    path = trace(trees[0], static_cast<int>(trees[0].q.size()) - 1);
    std::reverse(path.begin(), path.end());
    const auto tail = trace(trees[1], static_cast<int>(trees[1].q.size()) - 1);
    path.insert(path.end(), tail.begin() + 1, tail.end());
  }

  // Shortcut between random points on the path.
  for (int k = 0; k < 40 && path.size() > 2 && Clock::now() < deadline; ++k) {
    const double m = static_cast<double>(path.size() - 1);

    // Pick two random positions along the path, s0 < s1.
    double s0 = unit(rng) * m;
    double s1 = unit(rng) * m;
    if (s0 > s1) {
      std::swap(s0, s1);
    }

    // Find the segments they are on. Skip if it is the same segment.
    const int i0 = std::min(static_cast<int>(s0), static_cast<int>(m) - 1);
    const int i1 = std::min(static_cast<int>(s1), static_cast<int>(m) - 1);
    if (i0 == i1) {
      continue;
    }

    const VecX a = path[i0] + (s0 - i0) * (path[i0 + 1] - path[i0]);
    const VecX b = path[i1] + (s1 - i1) * (path[i1 + 1] - path[i1]);
    if (!checkLine(model, floors, a, b).clear) {
      continue;
    }

    // Replace the waypoints between them with the line's two ends.
    path.erase(path.begin() + i0 + 1, path.begin() + i1 + 1);
    path.insert(path.begin() + i0 + 1, {a, b});
  }
  return path;
}

std::string percent(double ratio) {
  const long rounded = std::lround(100 * std::min(ratio, 1e6));
  return std::to_string(rounded) + "%";
}

// How far a trajectory is from acceptable; 1 is about 100% over some limit.
double severity(const RobotModel& model, const Validation& v, double slack) {
  double worst = -slack / 0.05;
  for (int d = 0; d < model.numDofs(); ++d) {
    const Limits& l = model.dofs[d].limits;
    worst = std::max(worst, 10 * v.position_violation[d] / (l.upper - l.lower));
    for (const VecX* ratio : {&v.velocity, &v.acceleration, &v.jerk, &v.voltage, &v.stator_current, &v.supply_current}) {
      worst = std::max(worst, (*ratio)[d] - 1);
    }
  }
  return worst;
}

// Explains a failed plan by its root cause where there is a recognisable one.
// The optimizer spreads a violation over whatever is cheapest, so the limit its
// last attempt broke may have nothing to do with the real problem.
std::string diagnose(const RobotModel& model, const std::vector<Limits>& limits,
                     const std::vector<double>& floors, const Boundary& bc) {
  const int n = model.numDofs();

  // Returns a message if a motor exceeds a limit while holding the arm still at q.
  auto cannotHold = [&](const VecX& q, const char* where) -> std::string {
    VecX effort;
    model.inverseDynamics(model.forward(q), VecX::Zero(n), VecX::Zero(n), effort);

    double worst = 1 + kLimitTolerance;
    std::string out;
    for (int d = 0; d < n; ++d) {
      if (!model.dofs[d].motor) {
        continue;
      }

      const Motor& m = *model.dofs[d].motor;
      const MotorPoint p = motorPoint(m, effort[d], 0);
      const std::pair<double, const char*> uses[] = {
          {std::abs(p.current) / m.max_stator_current, "stator current"},
          {p.supply / m.max_supply_current, "supply current"},
          {std::abs(p.voltage) / m.max_voltage, "voltage"}};

      for (const auto& [ratio, what] : uses) {
        if (ratio > worst) {
          worst = ratio;
          out = model.dofs[d].name + " is too weak to hold still at the " + where + ": it needs " +
                percent(ratio) + " of its " + what + " limit";
        }
      }
    }
    return out;
  };

  // Check the start and the goal, if the arm is at rest there.
  if (bc.v0.isZero(1e-9)) {
    if (auto m = cannotHold(bc.q0, "start"); !m.empty()) {
      return m;
    }
  }
  if (bc.v1.isZero(1e-9)) {
    if (auto m = cannotHold(bc.q1, "goal"); !m.empty()) {
      return m;
    }
  }

  // Every joint braking as hard as its acceleration limit allows.
  double stop = 0;
  for (int d = 0; d < n; ++d) {
    stop = std::max(stop, std::abs(bc.v0[d]) / limits[d].acceleration);
  }
  if (stop > 0) {
    const auto braking = checkClearance(
        model, floors, bc.v0.cwiseAbs(), stop,
        [&](double t, VecX& q) {
          q = bc.q0;
          for (int d = 0; d < n; ++d) {
            const double a = limits[d].acceleration;
            const double s = std::min(t, std::abs(bc.v0[d]) / a);  // time spent braking so far
            q[d] += bc.v0[d] * s - std::copysign(a * s * s / 2, bc.v0[d]);
          }
        },
        true);
    if (!braking.clear) {
      return "moving too fast at the start: even at full braking, " + model.pairName(braking.pair) +
             " come too close";
    }
  }
  return {};
}

}  // namespace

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
    Optimizer optimizer(model_, options_, bc, limits, floors, deadline);
    optimizer.solve(c, h);
    result.iterations += optimizer.iterations;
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

  // Minimum travel time under the velocity and acceleration limits alone.
  auto moveTime = [&](const VecX& from, const VecX& to) {
    double t = 1e-3;
    for (int d = 0; d < n; ++d) {
      const double x = std::abs(to[d] - from[d]);
      const double v = limits[d].velocity;
      const double a = limits[d].acceleration;

      // Trapezoidal profile if the joint reaches top speed, else triangular.
      const bool reaches_top_speed = x > v * v / a;
      if (reaches_top_speed) {
        t = std::max(t, x / v + v / a);
      } else {
        t = std::max(t, 2 * std::sqrt(x / a));
      }

      // Leave time to brake from the start velocity.
      t = std::max(t, 2 * std::abs(bc.v0[d]) / a);
    }
    return t;
  };

  // First seed: straight line in joint space with a smoothstep profile.
  MatX seed(n, S + 3);
  for (int p = 0; p < S + 3; ++p) {
    const double s = std::clamp((p - 2.0) / (S - 2.0), 0.0, 1.0);
    seed.col(p) = bc.q0 + s * s * (3 - 2 * s) * delta;
  }

  // Optimize it even if the line collides: the optimizer can bend it around.
  const ClearanceResult line = checkLine(model_, floors, bc.q0, bc.q1);
  const bool direct = line.clear;
  attempt(seed, 1.3 * moveTime(bc.q0, bc.q1));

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

      // length[i]: travel time from the start to waypoint i.
      std::vector<double> length{0};
      for (size_t i = 1; i < path.size(); ++i) {
        length.push_back(length.back() + moveTime(path[i - 1], path[i]));
      }

      // Place the control points at equal time intervals along the path.
      size_t i = 1;
      for (int p = 0; p < S + 3; ++p) {
        const double s = std::clamp((p - 2.0) / (S - 2.0), 0.0, 1.0) * length.back();
        while (i + 1 < path.size() && length[i] < s) {
          ++i;
        }
        const double w = std::clamp((s - length[i - 1]) / (length[i] - length[i - 1]), 0.0, 1.0);
        seed.col(p) = path[i - 1] + w * (path[i] - path[i - 1]);
      }

      // Start 30% slower than the path's minimum time.
      attempt(seed, 1.3 * length.back());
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

}  // namespace trajopt
