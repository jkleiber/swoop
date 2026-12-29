#include "swoop/model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace swoop {

Mat3 rpyToMatrix(const Vec3& rpy) {
  return (Eigen::AngleAxisd(rpy.z(), Vec3::UnitZ()) * Eigen::AngleAxisd(rpy.y(), Vec3::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Vec3::UnitX()))
      .toRotationMatrix();
}

namespace {
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::invalid_argument(message);
  }
}

bool isFinite(const Pose& pose) {
  return pose.rotation.allFinite() && pose.translation.allFinite();
}
}  // namespace

void RobotModel::finalize() {
  require(!stages.empty(), "robot has no stages");
  require(!dofs.empty(), "robot has no actuated joints");
  require(gravity.allFinite(), "gravity must be finite");

  for (const Dof& dof : dofs) {
    const Limits& limits = dof.limits;
    require(
        std::isfinite(limits.lower) && std::isfinite(limits.upper) && limits.lower < limits.upper,
        dof.name + ": position limits must be finite with lower < upper");
    require(std::isfinite(limits.velocity) && limits.velocity > 0,
            dof.name + ": velocity limit must be > 0");
    require(std::isfinite(limits.acceleration) && limits.acceleration > 0,
            dof.name + ": acceleration limit must be > 0");
    require(limits.jerk > 0, dof.name + ": jerk limit must be > 0");

    if (dof.motor) {
      const Motor& motor = *dof.motor;
      require(motor.torque_constant > 0 && motor.velocity_constant > 0 && motor.resistance > 0 &&
                  motor.count > 0 && motor.gearing > 0,
              dof.name + ": motor constants, count and gearing must be > 0");
      require(std::isfinite(motor.torque_constant) && std::isfinite(motor.velocity_constant) &&
                  std::isfinite(motor.resistance) && std::isfinite(motor.gearing),
              dof.name + ": motor constants and gearing must be finite");
      require(motor.efficiency > 0 && motor.efficiency <= 1,
              dof.name + ": efficiency must be in (0, 1]");
      require(std::isfinite(motor.rotor_inertia) && motor.rotor_inertia >= 0,
              dof.name + ": rotor inertia must be finite and >= 0");
      require(motor.max_voltage > 0 && motor.bus_voltage > 0 && motor.max_stator_current > 0 &&
                  motor.max_supply_current > 0,
              dof.name + ": voltage and current limits must be > 0");
    }
  }

  std::vector<char> driven(dofs.size(), 0);
  for (int i = 0; i < static_cast<int>(stages.size()); ++i) {
    Stage& stage = stages[i];
    require(stage.parent >= -1 && stage.parent < i,
            stage.name + ": parent must be an earlier stage");
    require(stage.dof >= 0 && stage.dof < numDofs(), stage.name + ": bad dof index");
    require(stage.axis.allFinite() && stage.axis.norm() > 1e-9,
            stage.name + ": axis must be non-zero");
    require(isFinite(stage.origin), stage.name + ": origin must be finite");
    require(std::isfinite(stage.ratio) && std::isfinite(stage.offset),
            stage.name + ": ratio and offset must be finite");
    require(std::isfinite(stage.mass) && stage.mass >= 0,
            stage.name + ": mass must be finite and >= 0");
    require(stage.com.allFinite() && stage.inertia.allFinite(),
            stage.name + ": centre of mass and inertia must be finite");

    stage.axis.normalize();
    driven[stage.dof] = 1;
  }
  require(std::all_of(driven.begin(), driven.end(), [](char is_driven) { return is_driven; }),
          "every dof must move at least one stage");

  const int last_body = static_cast<int>(stages.size());
  for (int body = 0; body <= last_body; ++body) {
    for (const Shape& shape : shapesOf(body)) {
      require(isFinite(shape.pose) && std::isfinite(shape.radius),
              bodyName(body) + "/" + shape.name + ": collision shape must be finite");
      require(shape.half.allFinite() && shape.half.minCoeff() >= 0 && shape.radius >= 0 &&
                  shape.half.maxCoeff() + shape.radius > 0,
              bodyName(body) + "/" + shape.name + ": collision shape has no size");
    }
  }

  // Largest joint displacement magnitude of a stage over its range.
  auto travel = [&](const Stage& stage) {
    const Limits& limits = dofs[stage.dof].limits;
    const double at_lower = std::abs(stage.ratio * limits.lower + stage.offset);
    const double at_upper = std::abs(stage.ratio * limits.upper + stage.offset);
    return std::max(at_lower, at_upper);
  };

  // Bound the speed of each pair's relative motion per unit joint rate. For a
  // rotational joint that is the furthest any point of the shape can be from
  // the joint origin, with everything in between extended.
  auto add_rates = [&](int body, const Shape& shape, int stop, VecX& rates) {
    double reach = shape.pose.translation.norm() + shape.half.norm() + shape.radius;
    for (int i = body - 1; i != stop; i = stages[i].parent) {
      const Stage& stage = stages[i];
      if (stage.type == JointType::Linear) {
        rates[stage.dof] += std::abs(stage.ratio);
        reach += travel(stage);
      } else {
        rates[stage.dof] += std::abs(stage.ratio) * reach;
      }
      reach += stage.origin.translation.norm();
    }
  };

  auto shape_exists = [&](int body, int shape) {
    return body >= 0 && body <= last_body && shape >= 0 &&
           shape < static_cast<int>(shapesOf(body).size());
  };

  pair_rates_.clear();
  for (const CollisionPair& pair : pairs) {
    require(shape_exists(pair.body_a, pair.shape_a) && shape_exists(pair.body_b, pair.shape_b),
            "collision pair names a shape that does not exist");
    require(std::isfinite(pair.margin) && pair.margin >= 0, "collision margin must be >= 0");

    // Deepest common ancestor: joints above it move both shapes together.
    int ancestor_a = pair.body_a - 1;
    int ancestor_b = pair.body_b - 1;
    while (ancestor_a != ancestor_b) {
      // A parent always comes before its children, so step up from the later one.
      if (ancestor_a > ancestor_b) {
        ancestor_a = stages[ancestor_a].parent;
      } else {
        ancestor_b = stages[ancestor_b].parent;
      }
    }

    // Add up the rates of the joints between the ancestor and each shape.
    VecX rates = VecX::Zero(numDofs());
    add_rates(pair.body_a, shapesOf(pair.body_a)[pair.shape_a], ancestor_a, rates);
    add_rates(pair.body_b, shapesOf(pair.body_b)[pair.shape_b], ancestor_a, rates);
    pair_rates_.push_back(rates);
  }
}

bool RobotModel::hasMotors() const {
  return std::any_of(dofs.begin(), dofs.end(),
                     [](const Dof& dof) { return dof.motor.has_value(); });
}

std::string RobotModel::pairName(int pair) const {
  const CollisionPair& collision_pair = pairs[pair];
  return shapeName(collision_pair.body_a, collision_pair.shape_a) + " and " +
         shapeName(collision_pair.body_b, collision_pair.shape_b);
}

std::string RobotModel::shapeName(int body, int shape) const {
  const Shape& named_shape = shapesOf(body)[shape];
  const std::string owner = named_shape.obstacle ? "world" : bodyName(body);
  return owner + "/" + named_shape.name;
}

void RobotModel::forward(const VecX& position, Kinematics& out) const {
  out.bodies.resize(stages.size() + 1);
  out.axes.resize(stages.size());
  out.bodies[0] = Pose{};

  for (size_t i = 0; i < stages.size(); ++i) {
    const Stage& stage = stages[i];

    Pose& pose = out.bodies[i + 1];
    pose = out.bodies[stage.parent + 1] * stage.origin;
    out.axes[i] = pose.rotation * stage.axis;

    const double displacement = stage.ratio * position[stage.dof] + stage.offset;
    if (stage.type == JointType::Linear) {
      pose.translation += displacement * out.axes[i];
    } else {
      pose.rotation =
          pose.rotation * Eigen::AngleAxisd(displacement, stage.axis).toRotationMatrix();
    }
  }
}

Kinematics RobotModel::forward(const VecX& position) const {
  Kinematics kin;
  forward(position, kin);
  return kin;
}

void RobotModel::inverseDynamics(const Kinematics& kin, const VecX& velocity,
                                 const VecX& acceleration, VecX& effort) const {
  // Recursive Newton-Euler in world axes, moments taken about each link origin.
  struct Motion {
    Vec3 angular_velocity, angular_acceleration, acceleration, force, moment;
  };

  // Avoid heap allocation for up to 16 stages.
  constexpr size_t kStack = 16;
  Motion local[kStack + 1];
  std::vector<Motion> heap;
  Motion* motions = local;
  if (stages.size() > kStack) {
    heap.resize(stages.size() + 1);
    motions = heap.data();
  }

  // Outward pass: velocity, acceleration and inertial load of each link.
  // Accelerating the base upwards accounts for gravity.
  motions[0] = {Vec3::Zero(), Vec3::Zero(), -gravity, Vec3::Zero(), Vec3::Zero()};
  for (size_t i = 0; i < stages.size(); ++i) {
    const Stage& stage = stages[i];
    const Motion& parent = motions[stage.parent + 1];
    Motion& link = motions[i + 1];

    const Pose& pose = kin.bodies[i + 1];
    const Vec3& axis = kin.axes[i];
    const Vec3 offset = pose.translation - kin.bodies[stage.parent + 1].translation;
    const double joint_velocity = stage.ratio * velocity[stage.dof];
    const double joint_acceleration = stage.ratio * acceleration[stage.dof];

    // Motion inherited from the parent.
    link.acceleration = parent.acceleration + parent.angular_acceleration.cross(offset) +
                        parent.angular_velocity.cross(parent.angular_velocity.cross(offset));
    link.angular_velocity = parent.angular_velocity;
    link.angular_acceleration = parent.angular_acceleration;

    // Add this joint's own motion.
    if (stage.type == JointType::Linear) {
      link.acceleration +=
          joint_acceleration * axis + 2 * joint_velocity * parent.angular_velocity.cross(axis);
    } else {
      link.angular_velocity += joint_velocity * axis;
      link.angular_acceleration +=
          joint_acceleration * axis + joint_velocity * parent.angular_velocity.cross(axis);
    }

    link.force.setZero();
    link.moment.setZero();
    if (stage.mass > 0) {
      const Vec3 com_offset = pose.rotation * stage.com;
      link.force =
          stage.mass * (link.acceleration + link.angular_acceleration.cross(com_offset) +
                        link.angular_velocity.cross(link.angular_velocity.cross(com_offset)));
      const Vec3 local_velocity = pose.rotation.transpose() * link.angular_velocity;
      const Vec3 local_acceleration = pose.rotation.transpose() * link.angular_acceleration;
      link.moment = pose.rotation * (stage.inertia * local_acceleration +
                                     local_velocity.cross(stage.inertia * local_velocity)) +
                    com_offset.cross(link.force);
    }
  }

  // Inward pass: add up the loads from the tip back to the base.
  effort.setZero(numDofs());
  for (size_t i = stages.size(); i-- > 0;) {
    const Stage& stage = stages[i];
    const Motion& link = motions[i + 1];

    // Joint effort: the load's component along the joint axis.
    const Vec3& load = stage.type == JointType::Linear ? link.force : link.moment;
    effort[stage.dof] += stage.ratio * kin.axes[i].dot(load);

    Motion& parent = motions[stage.parent + 1];
    const Vec3 offset = kin.bodies[i + 1].translation - kin.bodies[stage.parent + 1].translation;
    parent.force += link.force;
    parent.moment += link.moment + offset.cross(link.force);
  }

  // Add the effort that accelerates the motor rotors.
  for (int joint = 0; joint < numDofs(); ++joint) {
    if (const auto& motor = dofs[joint].motor) {
      effort[joint] += motor->count * motor->rotor_inertia * motor->gearing * motor->gearing *
                       acceleration[joint];
    }
  }
}

Distance RobotModel::pairDistance(int pair, const Kinematics& kin, double cutoff) const {
  const CollisionPair& collision_pair = pairs[pair];
  return shapeDistance(shapesOf(collision_pair.body_a)[collision_pair.shape_a],
                       kin.bodies[collision_pair.body_a],
                       shapesOf(collision_pair.body_b)[collision_pair.shape_b],
                       kin.bodies[collision_pair.body_b], cutoff);
}

void RobotModel::addDistanceGradient(int pair, const Kinematics& kin, const Distance& distance,
                                     double scale, VecX& grad) const {
  // Adds the contribution of every joint between the base and the shape.
  auto chain = [&](int body, const Vec3& point, double sign) {
    for (int i = body - 1; i >= 0; i = stages[i].parent) {
      const Stage& stage = stages[i];
      const Vec3& axis = kin.axes[i];

      // The point's speed along the normal per unit joint speed.
      double speed;
      if (stage.type == JointType::Linear) {
        speed = distance.normal.dot(axis);
      } else {
        const Vec3 arm = point - kin.bodies[i + 1].translation;
        speed = distance.normal.dot(axis.cross(arm));
      }
      grad[stage.dof] += sign * scale * stage.ratio * speed;
    }
  };

  // Moving shape A along the normal increases the distance, moving shape B decreases it.
  chain(pairs[pair].body_a, distance.point_a, 1);
  chain(pairs[pair].body_b, distance.point_b, -1);
}

std::vector<RobotModel::Contact> RobotModel::contacts(const VecX& position,
                                                      std::optional<double> threshold) const {
  const Kinematics kin = forward(position);
  std::vector<Contact> out;
  for (int i = 0; i < static_cast<int>(pairs.size()); ++i) {
    const double limit = threshold.value_or(pairs[i].margin);
    const double distance = pairDistance(i, kin, limit).value;
    if (distance < limit) {
      out.push_back({i, distance});
    }
  }

  std::sort(out.begin(), out.end(), [](const Contact& first, const Contact& second) {
    return first.distance < second.distance;
  });
  return out;
}

}  // namespace swoop
