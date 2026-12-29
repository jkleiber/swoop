// JavaScript interface to the planner. Bad input is reported in the return value instead of thrown:
// load() returns { error }, plan() returns ok = false with a message, and a position with the wrong
// number of joints makes poses() return null and contacts() return an empty list.
#include <emscripten/bind.h>
#include <emscripten/val.h>

#include <memory>
#include <nlohmann/json.hpp>

#include "swoop/config.hpp"

using emscripten::val;
using namespace swoop;

namespace {

val toArray(const double* data, size_t size) {
  // slice() copies out of WASM memory, which may move when it grows.
  return val(emscripten::typed_memory_view(size, data)).call<val>("slice");
}
val toArray(const VecX& vector) {
  return toArray(vector.data(), static_cast<size_t>(vector.size()));
}

VecX toVector(const val& array) {
  if (array.isUndefined() || array.isNull()) {
    return {};
  }
  const auto numbers = emscripten::convertJSArrayToNumberVector<double>(array);
  return Eigen::Map<const VecX>(numbers.data(), static_cast<long>(numbers.size()));
}

void writeMatrix(const Pose& pose, double* out) {  // column-major 4x4, as three.js expects
  Eigen::Map<Eigen::Matrix4d> matrix(out);
  matrix.setIdentity();
  matrix.topLeftCorner<3, 3>() = pose.rotation;
  matrix.topRightCorner<3, 1>() = pose.translation;
}

class WasmPlanner {
 public:
  explicit WasmPlanner(Config config)
      : planner_(std::move(config.model), config.options) {}

  val joints() const {
    val out = val::array();
    for (const Dof& dof : model().dofs) {
      val joint = val::object();
      joint.set("name", dof.name);
      joint.set("lower", dof.limits.lower);
      joint.set("upper", dof.limits.upper);
      joint.set("maxVelocity", dof.limits.velocity);
      out.call<void>("push", joint);
    }

    // Copy the joint type from the stage that has the joint's name.
    for (const Stage& stage : model().stages) {
      if (model().dofs[stage.dof].name == stage.name) {
        const std::string type = stage.type == JointType::Linear ? "linear" : "rotational";
        out[stage.dof].set("type", type);
      }
    }
    return out;
  }

  val bodies() const {
    val out = val::array();
    for (size_t body = 0; body <= model().stages.size(); ++body) {
      out.call<void>("push", model().bodyName(static_cast<int>(body)));
    }
    return out;
  }

  /// Collision primitives: rounded boxes with a pose in their body's frame.
  val shapes() const {
    val out = val::array();
    for (int body = 0; body <= static_cast<int>(model().stages.size()); ++body) {
      for (const Shape& shape : model().shapesOf(body)) {
        double matrix[16];
        writeMatrix(shape.pose, matrix);
        val object = val::object();
        object.set("body", body);
        object.set("name", shape.name);
        object.set("obstacle", shape.obstacle);
        object.set("half", toArray(shape.half.data(), 3));
        object.set("radius", shape.radius);
        object.set("matrix", toArray(matrix, 16));
        out.call<void>("push", object);
      }
    }
    return out;
  }

  /// One column-major 4x4 per body, concatenated.
  val poses(val position) const {
    const VecX pose = toVector(position);
    if (pose.size() != model().numDofs()) {
      return val::null();
    }

    const Kinematics kin = model().forward(pose);
    std::vector<double> matrices(16 * kin.bodies.size());
    for (size_t i = 0; i < kin.bodies.size(); ++i) {
      writeMatrix(kin.bodies[i], &matrices[16 * i]);
    }
    return toArray(matrices.data(), matrices.size());
  }

  /// Every pair of shapes that is checked, as "body/shape and body/shape".
  val checkedPairs() const {
    val out = val::array();
    for (int i = 0; i < static_cast<int>(model().pairs.size()); ++i) {
      out.call<void>("push", model().pairName(i));
    }
    return out;
  }

  /// Pairs closer than their margin.
  val contacts(val position) const {
    val out = val::array();
    const VecX pose = toVector(position);
    if (pose.size() != model().numDofs()) {
      return out;
    }
    for (const auto& contact : model().contacts(pose)) {
      const CollisionPair& pair = model().pairs[contact.pair];
      val object = val::object();
      object.set("name", model().pairName(contact.pair));
      object.set("distance", contact.distance);
      object.set("bodyA", pair.body_a);
      object.set("shapeA", model().shapesOf(pair.body_a)[pair.shape_a].name);
      object.set("bodyB", pair.body_b);
      object.set("shapeB", model().shapesOf(pair.body_b)[pair.shape_b].name);
      out.call<void>("push", object);
    }
    return out;
  }

  /// Plans and samples the result every `period` seconds.
  val plan(val request, double period) const {
    // Convert the request. Missing fields keep their defaults.
    PlanRequest req;
    req.start_position = toVector(request["start"]);
    req.start_velocity = toVector(request["startVelocity"]);
    req.start_acceleration = toVector(request["startAcceleration"]);
    req.goal_position = toVector(request["goal"]);
    if (!request["velocityScale"].isUndefined()) {
      req.velocity_scale = request["velocityScale"].as<double>();
    }
    if (!request["accelerationScale"].isUndefined()) {
      req.acceleration_scale = request["accelerationScale"].as<double>();
    }

    const PlanResult result = planner_.plan(req);

    // Return the status and message, even on failure.
    val out = val::object();
    out.set("ok", result.ok());
    out.set("status", std::string(toString(result.status)));
    out.set("message", result.message);
    out.set("solveTime", result.solve_time);
    if (!result.ok()) {
      return out;
    }

    const Trajectory& trajectory = result.trajectory;
    const int count = static_cast<int>(std::ceil(trajectory.duration() / period)) + 1;
    MatX positions(model().numDofs(), count);
    MatX velocities = positions;
    MatX accelerations = positions;
    for (int i = 0; i < count; ++i) {
      const State state = trajectory.sample(i * period);
      positions.col(i) = state.position;
      velocities.col(i) = state.velocity;
      accelerations.col(i) = state.acceleration;
    }

    out.set("duration", trajectory.duration());
    out.set("period", period);
    out.set("positions", toArray(positions.data(), static_cast<size_t>(positions.size())));
    out.set("velocities", toArray(velocities.data(), static_cast<size_t>(velocities.size())));
    out.set("accelerations",
            toArray(accelerations.data(), static_cast<size_t>(accelerations.size())));

    const Validation& validation = result.validation;
    out.set("minDistance", validation.min_distance);
    std::string closest;
    if (validation.closest_pair >= 0) {
      closest = model().pairName(validation.closest_pair);
    }
    out.set("closestPair", closest);

    // Peak of each quantity divided by its limit.
    val peaks = val::object();
    peaks.set("velocity", toArray(validation.velocity));
    peaks.set("acceleration", toArray(validation.acceleration));
    peaks.set("voltage", toArray(validation.voltage));
    peaks.set("statorCurrent", toArray(validation.stator_current));
    peaks.set("supplyCurrent", toArray(validation.supply_current));
    out.set("peaks", peaks);
    return out;
  }

 private:
  const RobotModel& model() const { return planner_.model(); }
  Planner planner_;
};

/// Returns { planner, config } or { error }. `config` is comment-free JSON.
val load(const std::string& json) {
  val out = val::object();
  try {
    auto planner = std::make_shared<WasmPlanner>(parseConfig(json));
    out.set("config", nlohmann::json::parse(json, nullptr, true, true).dump());
    out.set("planner", planner);
  } catch (const std::exception& error) {
    out.set("error", std::string(error.what()));
  }
  return out;
}

}  // namespace

EMSCRIPTEN_BINDINGS(swoop) {
  emscripten::class_<WasmPlanner>("Planner")
      .smart_ptr<std::shared_ptr<WasmPlanner>>("PlannerPtr")
      .function("joints", &WasmPlanner::joints)
      .function("bodies", &WasmPlanner::bodies)
      .function("shapes", &WasmPlanner::shapes)
      .function("poses", &WasmPlanner::poses)
      .function("checkedPairs", &WasmPlanner::checkedPairs)
      .function("contacts", &WasmPlanner::contacts)
      .function("plan", &WasmPlanner::plan);
  emscripten::function("load", &load);
}
