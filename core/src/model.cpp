#include "trajopt/model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace trajopt {

Mat3 rpyToMatrix(const Vec3& rpy) {
  return (Eigen::AngleAxisd(rpy.z(), Vec3::UnitZ()) * Eigen::AngleAxisd(rpy.y(), Vec3::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Vec3::UnitX()))
      .toRotationMatrix();
}

namespace {
void require(bool ok, const std::string& message) {
  if (!ok) {
    throw std::invalid_argument(message);
  }
}
}  // namespace

void RobotModel::finalize() {
  require(!stages.empty(), "robot has no stages");
  require(!dofs.empty(), "robot has no actuated joints");
  require(gravity.allFinite(), "gravity must be finite");

  for (const Dof& d : dofs) {
    const Limits& l = d.limits;
    require(std::isfinite(l.lower) && std::isfinite(l.upper) && l.lower < l.upper,
            d.name + ": position limits must be finite with lower < upper");
    require(std::isfinite(l.velocity) && l.velocity > 0, d.name + ": velocity limit must be > 0");
    require(std::isfinite(l.acceleration) && l.acceleration > 0,
            d.name + ": acceleration limit must be > 0");
    require(l.jerk > 0, d.name + ": jerk limit must be > 0");

    if (d.motor) {
      const Motor& m = *d.motor;
      require(m.kt > 0 && m.kv > 0 && m.resistance > 0 && m.count > 0 && m.gearing > 0,
              d.name + ": motor constants, count and gearing must be > 0");
      require(m.efficiency > 0 && m.efficiency <= 1, d.name + ": efficiency must be in (0, 1]");
      require(m.rotor_inertia >= 0, d.name + ": rotor inertia must be >= 0");
      require(m.max_voltage > 0 && m.bus_voltage > 0 && m.max_stator_current > 0 &&
                  m.max_supply_current > 0,
              d.name + ": voltage and current limits must be > 0");
    }
  }

  std::vector<char> driven(dofs.size(), 0);
  for (int i = 0; i < static_cast<int>(stages.size()); ++i) {
    Stage& s = stages[i];
    require(s.parent >= -1 && s.parent < i, s.name + ": parent must be an earlier stage");
    require(s.dof >= 0 && s.dof < numDofs(), s.name + ": bad dof index");
    require(s.axis.allFinite() && s.axis.norm() > 1e-9, s.name + ": axis must be non-zero");
    require(s.mass >= 0, s.name + ": mass must be >= 0");

    s.axis.normalize();
    driven[s.dof] = 1;
  }
  require(std::all_of(driven.begin(), driven.end(), [](char c) { return c; }),
          "every dof must move at least one stage");

  for (int b = 0; b <= static_cast<int>(stages.size()); ++b) {
    for (const Shape& s : shapesOf(b)) {
      require(s.half.allFinite() && s.half.minCoeff() >= 0 && s.radius >= 0 &&
                  s.half.maxCoeff() + s.radius > 0,
              bodyName(b) + "/" + s.name + ": collision shape has no size");
    }
  }

  // Largest joint displacement magnitude of a stage over its range.
  auto travel = [&](const Stage& s) {
    const Limits& l = dofs[s.dof].limits;
    const double at_lower = std::abs(s.ratio * l.lower + s.offset);
    const double at_upper = std::abs(s.ratio * l.upper + s.offset);
    return std::max(at_lower, at_upper);
  };

  // Bound the speed of each pair's relative motion per unit joint rate. For a
  // rotational joint that is the furthest any point of the shape can be from
  // the joint origin, with everything in between extended.
  auto addRates = [&](int body, const Shape& shape, int stop, VecX& rates) {
    double reach = shape.pose.p.norm() + shape.half.norm() + shape.radius;
    for (int i = body - 1; i != stop; i = stages[i].parent) {
      const Stage& s = stages[i];
      if (s.type == JointType::Linear) {
        rates[s.dof] += std::abs(s.ratio);
        reach += travel(s);
      } else {
        rates[s.dof] += std::abs(s.ratio) * reach;
      }
      reach += s.origin.p.norm();
    }
  };

  pair_rates_.clear();
  for (const CollisionPair& p : pairs) {
    require(std::isfinite(p.margin) && p.margin >= 0, "collision margin must be >= 0");

    // Deepest common ancestor: joints above it move both shapes together.
    int a = p.body_a - 1;
    int b = p.body_b - 1;
    while (a != b) {
      // A parent always comes before its children, so step up from the later one.
      if (a > b) {
        a = stages[a].parent;
      } else {
        b = stages[b].parent;
      }
    }

    // Add up the rates of the joints between the ancestor and each shape.
    VecX rates = VecX::Zero(numDofs());
    addRates(p.body_a, shapesOf(p.body_a).at(p.shape_a), a, rates);
    addRates(p.body_b, shapesOf(p.body_b).at(p.shape_b), a, rates);
    pair_rates_.push_back(rates);
  }
}

std::string RobotModel::pairName(int i) const {
  const CollisionPair& p = pairs[i];
  return shapeName(p.body_a, p.shape_a) + " and " + shapeName(p.body_b, p.shape_b);
}

std::string RobotModel::shapeName(int body, int shape) const {
  const Shape& s = shapesOf(body)[shape];
  const std::string owner = s.obstacle ? "world" : bodyName(body);
  return owner + "/" + s.name;
}

void RobotModel::forward(const VecX& q, Kinematics& out) const {
  out.bodies.resize(stages.size() + 1);
  out.axes.resize(stages.size());
  out.bodies[0] = Pose{};

  for (size_t i = 0; i < stages.size(); ++i) {
    const Stage& s = stages[i];

    Pose& T = out.bodies[i + 1];
    T = out.bodies[s.parent + 1] * s.origin;
    out.axes[i] = T.R * s.axis;

    const double x = s.ratio * q[s.dof] + s.offset;
    if (s.type == JointType::Linear) {
      T.p += x * out.axes[i];
    } else {
      T.R = T.R * Eigen::AngleAxisd(x, s.axis).toRotationMatrix();
    }
  }
}

Kinematics RobotModel::forward(const VecX& q) const {
  Kinematics k;
  forward(q, k);
  return k;
}

void RobotModel::inverseDynamics(const Kinematics& kin, const VecX& qd, const VecX& qdd,
                                 VecX& effort) const {
  // Recursive Newton-Euler in world axes, moments taken about each link origin.
  struct Motion {
    Vec3 w, dw, a, f, n;
  };

  // Avoid heap allocation for up to 16 stages.
  constexpr size_t kStack = 16;
  Motion local[kStack + 1];
  std::vector<Motion> heap;
  Motion* m = local;
  if (stages.size() > kStack) {
    heap.resize(stages.size() + 1);
    m = heap.data();
  }

  // Outward pass: velocity, acceleration and inertial load of each link.
  // Accelerating the base upwards accounts for gravity.
  m[0] = {Vec3::Zero(), Vec3::Zero(), -gravity, Vec3::Zero(), Vec3::Zero()};
  for (size_t i = 0; i < stages.size(); ++i) {
    const Stage& s = stages[i];
    const Motion& P = m[s.parent + 1];
    Motion& M = m[i + 1];

    // Joint axis z, offset from the parent r, speed v and acceleration acc.
    const Pose& T = kin.bodies[i + 1];
    const Vec3& z = kin.axes[i];
    const Vec3 r = T.p - kin.bodies[s.parent + 1].p;
    const double v = s.ratio * qd[s.dof];
    const double acc = s.ratio * qdd[s.dof];

    // Motion inherited from the parent.
    M.a = P.a + P.dw.cross(r) + P.w.cross(P.w.cross(r));
    M.w = P.w;
    M.dw = P.dw;

    // Add this joint's own motion.
    if (s.type == JointType::Linear) {
      M.a += acc * z + 2 * v * P.w.cross(z);
    } else {
      M.w += v * z;
      M.dw += acc * z + v * P.w.cross(z);
    }

    M.f.setZero();
    M.n.setZero();
    if (s.mass > 0) {
      const Vec3 c = T.R * s.com;
      M.f = s.mass * (M.a + M.dw.cross(c) + M.w.cross(M.w.cross(c)));
      const Vec3 w_l = T.R.transpose() * M.w;
      const Vec3 dw_l = T.R.transpose() * M.dw;
      M.n = T.R * (s.inertia * dw_l + w_l.cross(s.inertia * w_l)) + c.cross(M.f);
    }
  }

  // Inward pass: add up the loads from the tip back to the base.
  effort.setZero(numDofs());
  for (size_t i = stages.size(); i-- > 0;) {
    const Stage& s = stages[i];
    const Motion& M = m[i + 1];

    // Joint effort: the load's component along the joint axis.
    const Vec3& load = s.type == JointType::Linear ? M.f : M.n;
    effort[s.dof] += s.ratio * kin.axes[i].dot(load);

    Motion& P = m[s.parent + 1];
    const Vec3 r = kin.bodies[i + 1].p - kin.bodies[s.parent + 1].p;
    P.f += M.f;
    P.n += M.n + r.cross(M.f);
  }

  // Add the effort that accelerates the motor rotors.
  for (int d = 0; d < numDofs(); ++d) {
    if (const auto& mo = dofs[d].motor) {
      effort[d] += mo->count * mo->rotor_inertia * mo->gearing * mo->gearing * qdd[d];
    }
  }
}

Distance RobotModel::pairDistance(int i, const Kinematics& kin, double cutoff) const {
  const CollisionPair& p = pairs[i];
  return shapeDistance(shapesOf(p.body_a)[p.shape_a], kin.bodies[p.body_a],
                       shapesOf(p.body_b)[p.shape_b], kin.bodies[p.body_b], cutoff);
}

void RobotModel::addDistanceGradient(int pair, const Kinematics& kin, const Distance& d,
                                     double scale, VecX& grad) const {
  // Adds the contribution of every joint between the base and the shape.
  auto chain = [&](int body, const Vec3& point, double sign) {
    for (int i = body - 1; i >= 0; i = stages[i].parent) {
      const Stage& s = stages[i];
      const Vec3& z = kin.axes[i];

      // g: the point's speed along the normal per unit joint speed.
      double g;
      if (s.type == JointType::Linear) {
        g = d.normal.dot(z);
      } else {
        const Vec3 arm = point - kin.bodies[i + 1].p;
        g = d.normal.dot(z.cross(arm));
      }
      grad[s.dof] += sign * scale * s.ratio * g;
    }
  };

  // Moving a along the normal increases the distance, moving b decreases it.
  chain(pairs[pair].body_a, d.point_a, 1);
  chain(pairs[pair].body_b, d.point_b, -1);
}

std::vector<RobotModel::Contact> RobotModel::contacts(const VecX& q,
                                                      std::optional<double> threshold) const {
  const Kinematics kin = forward(q);
  std::vector<Contact> out;
  for (int i = 0; i < static_cast<int>(pairs.size()); ++i) {
    const double limit = threshold.value_or(pairs[i].margin);
    const double d = pairDistance(i, kin, limit).value;
    if (d < limit) {
      out.push_back({i, d});
    }
  }

  std::sort(out.begin(), out.end(),
            [](const Contact& a, const Contact& b) { return a.distance < b.distance; });
  return out;
}

}  // namespace trajopt
