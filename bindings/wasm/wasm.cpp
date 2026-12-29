// JavaScript interface to the planner. Calls that can fail on user input return
// an object with an `error` string instead of throwing.
#include <emscripten/bind.h>
#include <emscripten/val.h>

#include <memory>
#include <nlohmann/json.hpp>

#include "trajopt/config.hpp"

using emscripten::val;
using namespace trajopt;

namespace {

val toArray(const double* data, size_t size) {
  // slice() copies out of WASM memory, which may move when it grows.
  return val(emscripten::typed_memory_view(size, data)).call<val>("slice");
}
val toArray(const VecX& v) { return toArray(v.data(), static_cast<size_t>(v.size())); }

VecX toVector(const val& v) {
  if (v.isUndefined() || v.isNull()) {
    return {};
  }
  const auto x = emscripten::convertJSArrayToNumberVector<double>(v);
  return Eigen::Map<const VecX>(x.data(), static_cast<long>(x.size()));
}

void writeMatrix(const Pose& p, double* m) {  // column-major 4x4, as three.js expects
  Eigen::Map<Eigen::Matrix4d> M(m);
  M.setIdentity();
  M.topLeftCorner<3, 3>() = p.R;
  M.topRightCorner<3, 1>() = p.p;
}

class WasmPlanner {
 public:
  explicit WasmPlanner(Config c)
      : planner_(std::move(c.model), c.options) {}

  val joints() const {
    val out = val::array();
    for (const Dof& d : model().dofs) {
      val j = val::object();
      j.set("name", d.name);
      j.set("lower", d.limits.lower);
      j.set("upper", d.limits.upper);
      j.set("maxVelocity", d.limits.velocity);
      out.call<void>("push", j);
    }

    // Copy the joint type from the stage that has the joint's name.
    for (const Stage& s : model().stages) {
      if (model().dofs[s.dof].name == s.name) {
        const std::string type = s.type == JointType::Linear ? "linear" : "rotational";
        out[s.dof].set("type", type);
      }
    }
    return out;
  }

  val bodies() const {
    val out = val::array();
    for (size_t b = 0; b <= model().stages.size(); ++b) {
      out.call<void>("push", model().bodyName(static_cast<int>(b)));
    }
    return out;
  }

  /// Collision primitives: rounded boxes with a pose in their body's frame.
  val shapes() const {
    val out = val::array();
    for (int b = 0; b <= static_cast<int>(model().stages.size()); ++b) {
      for (const Shape& s : model().shapesOf(b)) {
        double m[16];
        writeMatrix(s.pose, m);
        val o = val::object();
        o.set("body", b);
        o.set("name", s.name);
        o.set("obstacle", s.obstacle);
        o.set("half", toArray(s.half.data(), 3));
        o.set("radius", s.radius);
        o.set("matrix", toArray(m, 16));
        out.call<void>("push", o);
      }
    }
    return out;
  }

  /// One column-major 4x4 per body, concatenated.
  val poses(val q) const {
    const VecX x = toVector(q);
    if (x.size() != model().numDofs()) {
      return val::null();
    }

    const Kinematics k = model().forward(x);
    std::vector<double> m(16 * k.bodies.size());
    for (size_t i = 0; i < k.bodies.size(); ++i) {
      writeMatrix(k.bodies[i], &m[16 * i]);
    }
    return toArray(m.data(), m.size());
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
  val contacts(val q) const {
    val out = val::array();
    const VecX x = toVector(q);
    if (x.size() != model().numDofs()) {
      return out;
    }
    for (const auto& c : model().contacts(x)) {
      const CollisionPair& p = model().pairs[c.pair];
      val o = val::object();
      o.set("name", model().pairName(c.pair));
      o.set("distance", c.distance);
      o.set("bodyA", p.body_a);
      o.set("shapeA", model().shapesOf(p.body_a)[p.shape_a].name);
      o.set("bodyB", p.body_b);
      o.set("shapeB", model().shapesOf(p.body_b)[p.shape_b].name);
      out.call<void>("push", o);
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

    const PlanResult r = planner_.plan(req);

    // Return the status and message, even on failure.
    val out = val::object();
    out.set("ok", r.ok());
    out.set("status", std::string(toString(r.status)));
    out.set("message", r.message);
    out.set("solveTime", r.solve_time);
    if (!r.ok()) {
      return out;
    }

    const Trajectory& t = r.trajectory;
    const int count = static_cast<int>(std::ceil(t.duration() / period)) + 1;
    MatX q(model().numDofs(), count);
    MatX qd = q;
    MatX qdd = q;
    for (int i = 0; i < count; ++i) {
      const State s = t.sample(i * period);
      q.col(i) = s.position;
      qd.col(i) = s.velocity;
      qdd.col(i) = s.acceleration;
    }

    out.set("duration", t.duration());
    out.set("period", period);
    out.set("positions", toArray(q.data(), static_cast<size_t>(q.size())));
    out.set("velocities", toArray(qd.data(), static_cast<size_t>(qd.size())));
    out.set("accelerations", toArray(qdd.data(), static_cast<size_t>(qdd.size())));

    const Validation& v = r.validation;
    out.set("minDistance", v.min_distance);
    std::string closest;
    if (v.closest_pair >= 0) {
      closest = model().pairName(v.closest_pair);
    }
    out.set("closestPair", closest);

    // Peak of each quantity divided by its limit.
    val peaks = val::object();
    peaks.set("velocity", toArray(v.velocity));
    peaks.set("acceleration", toArray(v.acceleration));
    peaks.set("voltage", toArray(v.voltage));
    peaks.set("statorCurrent", toArray(v.stator_current));
    peaks.set("supplyCurrent", toArray(v.supply_current));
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
  } catch (const std::exception& e) {
    out.set("error", std::string(e.what()));
  }
  return out;
}

}  // namespace

EMSCRIPTEN_BINDINGS(trajopt) {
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
