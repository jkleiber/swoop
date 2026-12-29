#pragma once
// Robot description: a tree of stages, each a joint plus the rigid link it moves.
// All quantities are SI (metres, radians, kilograms, volts, amps).

#include <Eigen/Dense>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace swoop {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using VecX = Eigen::VectorXd;
using MatX = Eigen::MatrixXd;

inline constexpr double kInf = std::numeric_limits<double>::infinity();

/// Rigid transform.
struct Pose {
  Mat3 rotation = Mat3::Identity();
  Vec3 translation = Vec3::Zero();
  Pose operator*(const Pose& other) const {
    return {rotation * other.rotation, rotation * other.translation + translation};
  }
  Vec3 operator*(const Vec3& point) const { return rotation * point + translation; }
};

/// Rotation from fixed-axis roll/pitch/yaw (same convention as URDF).
Mat3 rpyToMatrix(const Vec3& rpy);

/// Convex collision primitive: a box with half extents `half` (any may be zero)
/// inflated by `radius`. Covers spheres, capsules, boxes and rounded boxes.
struct Shape {
  std::string name;
  Pose pose;  // in the owning link's frame
  Vec3 half = Vec3::Zero();
  double radius = 0;
  bool obstacle = false;  // a world object rather than part of the robot's base

  static Shape sphere(std::string name, const Vec3& center, double radius);
  static Shape capsule(std::string name, const Vec3& start, const Vec3& end, double radius);
  static Shape box(std::string name, const Vec3& size, const Pose& pose = {});
};

/// Motors driving one joint. Currents are per motor.
struct Motor {
  double torque_constant = 0;    // N*m / A
  double velocity_constant = 0;  // (rad/s) / V
  double resistance = 0;         // ohm
  int count = 1;
  double gearing = 1;  // motor radians per joint unit (rad or m)
  double efficiency = 1;
  double rotor_inertia = 0;  // kg*m^2, per motor
  double bus_voltage = 12;
  double max_voltage = 12;
  double max_stator_current = kInf;
  double max_supply_current = kInf;
};

struct Limits {
  double lower = 0;
  double upper = 0;
  double velocity = 0;
  double acceleration = 0;
  double jerk = kInf;
};

enum class JointType {
  Linear,
  Rotational,
};

struct Stage {
  std::string name;
  JointType type = JointType::Rotational;
  int parent = -1;  // stage index; -1 is the fixed base
  Pose origin;      // joint frame in the parent link frame, at zero position
  Vec3 axis = Vec3::UnitZ();

  // stage position = ratio * joint position + offset. Stages may share a dof (e.g. a
  // cascade elevator, where one motor extends several stages).
  int dof = 0;
  double ratio = 1;
  double offset = 0;

  double mass = 0;
  Vec3 com = Vec3::Zero();
  Mat3 inertia = Mat3::Zero();  // about the centre of mass, link axes
  std::vector<Shape> shapes;
};

struct Dof {
  std::string name;
  Limits limits;
  std::optional<Motor> motor;
};

/// Two shapes that must stay at least `margin` apart.
/// Body index 0 is the base (including world obstacles), i + 1 is stage i.
struct CollisionPair {
  int body_a = 0;
  int shape_a = 0;
  int body_b = 0;
  int shape_b = 0;
  double margin = 0;
};

struct Distance {
  double value = kInf;  // m; negative when penetrating

  // Closest point on each shape, in the frame of the poses.
  Vec3 point_a = Vec3::Zero();
  Vec3 point_b = Vec3::Zero();
  Vec3 normal = Vec3::UnitZ();  // unit vector from shape B towards shape A
};

/// Signed distance between two posed shapes. If they are certainly further apart
/// than `cutoff`, may return a lower bound (still > cutoff) without witnesses.
Distance shapeDistance(const Shape& shape_a, const Pose& pose_a, const Shape& shape_b,
                       const Pose& pose_b, double cutoff = kInf);

struct Kinematics {
  std::vector<Pose> bodies;  // size stages + 1; [0] is the base
  std::vector<Vec3> axes;    // joint axes in the world frame, size stages
};

class RobotModel {
 public:
  std::string name;
  Vec3 gravity{0, 0, -9.81};
  std::vector<Stage> stages;
  std::vector<Dof> dofs;
  std::vector<Shape> base_shapes;
  std::vector<CollisionPair> pairs;

  /// Checks consistency and precomputes bounds. Call after editing the fields.
  /// Throws std::invalid_argument.
  void finalize();

  int numDofs() const { return static_cast<int>(dofs.size()); }
  bool hasMotors() const;  // whether any joint has one
  const std::vector<Shape>& shapesOf(int body) const {
    return body == 0 ? base_shapes : stages[body - 1].shapes;
  }
  std::string bodyName(int body) const { return body == 0 ? "base" : stages[body - 1].name; }

  /// "stage/shape", "base/shape" or "world/shape", as used in configuration files.
  std::string shapeName(int body, int shape) const;
  std::string pairName(int pair) const;

  void forward(const VecX& position, Kinematics& out) const;
  Kinematics forward(const VecX& position) const;

  /// Actuator effort per dof (N*m or N) required for the given motion,
  /// including gravity and reflected rotor inertia. `kin` must be the kinematics at the same
  /// instant.
  void inverseDynamics(const Kinematics& kin, const VecX& velocity, const VecX& acceleration,
                       VecX& effort) const;

  Distance pairDistance(int pair, const Kinematics& kin, double cutoff = kInf) const;

  /// Gradient of pairDistance with respect to position (added into `grad`).
  void addDistanceGradient(int pair, const Kinematics& kin, const Distance& distance, double scale,
                           VecX& grad) const;

  /// Upper bound on how fast a pair's distance can change per unit speed of each joint.
  const VecX& pairRate(int pair) const { return pair_rates_[pair]; }

  struct Contact {
    int pair;
    double distance;
  };

  /// Pairs closer than their margin (or `threshold` if given), closest first.
  std::vector<Contact> contacts(const VecX& position, std::optional<double> threshold = {}) const;

 private:
  std::vector<VecX> pair_rates_;
};

}  // namespace swoop
