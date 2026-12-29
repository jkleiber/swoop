#include "trajopt/config.hpp"

#include <fstream>
#include <initializer_list>
#include <map>
#include <nlohmann/json.hpp>
#include <numbers>
#include <set>
#include <sstream>
#include <stdexcept>

namespace trajopt {
namespace {

using nlohmann::json;

[[noreturn]] void fail(const std::string& where, const std::string& what) {
  throw std::invalid_argument(where + ": " + what);
}

// A JSON object plus its path, so every error names the exact field. Unknown
// keys are rejected: a misspelled limit must not be silently ignored.
class Node {
 public:
  Node(const json& j, std::string path, std::initializer_list<const char*> allowed)
      : j_(j),
        path_(std::move(path)) {
    if (!j.is_object()) {
      fail(path_, "expected an object");
    }

    const std::set<std::string> ok(allowed.begin(), allowed.end());
    for (const auto& [key, _] : j.items()) {
      if (!ok.count(key)) {
        fail(path_ + "." + key, "unknown field");
      }
    }
  }

  // has(): is the field present. at(): its full path, for error messages.
  bool has(const char* k) const { return j_.contains(k); }
  std::string at(const char* k) const { return path_ + "." + k; }
  const std::string& path() const { return path_; }
  const json& raw(const char* k) const {
    if (!has(k)) {
      fail(at(k), "required field is missing");
    }
    return j_.at(k);
  }

  // Typed getters. They fail with the field's path if the type is wrong.
  double num(const char* k) const { return number(raw(k), at(k)); }
  double num(const char* k, double fallback) const { return has(k) ? num(k) : fallback; }
  std::string str(const char* k) const { return string(raw(k), at(k)); }
  std::string str(const char* k, const std::string& fallback) const {
    return has(k) ? str(k) : fallback;
  }
  Vec3 vec3(const char* k, const Vec3& fallback) const {
    return has(k) ? toVec3(raw(k), at(k)) : fallback;
  }
  Vec3 vec3(const char* k) const { return toVec3(raw(k), at(k)); }
  Pose pose(const char* k) const {
    Pose p;
    if (!has(k)) {
      return p;
    }
    const Node n(raw(k), at(k), {"xyz", "rpy"});
    p.p = n.vec3("xyz", Vec3::Zero());
    p.R = rpyToMatrix(n.vec3("rpy", Vec3::Zero()));
    return p;
  }

  static double number(const json& j, const std::string& path) {
    if (!j.is_number()) {
      fail(path, "expected a number");
    }
    return j.get<double>();
  }
  static std::string string(const json& j, const std::string& path) {
    if (!j.is_string()) {
      fail(path, "expected a string");
    }
    return j.get<std::string>();
  }
  static Vec3 toVec3(const json& j, const std::string& path) {
    if (!j.is_array() || j.size() != 3) {
      fail(path, "expected an array of 3 numbers");
    }
    return {number(j[0], path), number(j[1], path), number(j[2], path)};
  }

 private:
  const json& j_;
  std::string path_;
};

const json& array(const json& j, const std::string& path) {
  if (!j.is_array()) {
    fail(path, "expected an array");
  }
  return j;
}

std::vector<Shape> parseShapes(const json& j, const std::string& path) {
  std::vector<Shape> out;
  std::set<std::string> names;
  for (size_t i = 0; i < array(j, path).size(); ++i) {
    const std::string at = path + "[" + std::to_string(i) + "]";
    const Node n(j[i], at, {"name", "type", "radius", "center", "from", "to", "size", "origin"});
    const std::string name = n.str("name", "shape" + std::to_string(i));
    const std::string type = n.str("type");
    if (!names.insert(name).second) {
      fail(at, "duplicate shape name '" + name + "'");
    }

    if (type == "sphere") {
      out.push_back(Shape::sphere(name, n.vec3("center", Vec3::Zero()), n.num("radius")));
    } else if (type == "capsule") {
      out.push_back(Shape::capsule(name, n.vec3("from"), n.vec3("to"), n.num("radius")));
    } else if (type == "box") {
      out.push_back(Shape::box(name, n.vec3("size"), n.pose("origin")));
      out.back().radius = n.num("radius", 0);
    } else {
      fail(n.at("type"), "unknown shape '" + type + "' (sphere, capsule or box)");
    }
  }
  return out;
}

struct MotorPreset {
  double stall_torque, stall_current, free_current, free_rpm;
};

// 12 V datasheet values, matching WPILib's DCMotor.
const std::map<std::string, MotorPreset>& motorPresets() {
  static const std::map<std::string, MotorPreset> presets = {
      {"kraken_x60", {7.09, 366, 2, 6000}},
      {"kraken_x60_foc", {9.37, 483, 2, 5800}},
      {"kraken_x44", {4.11, 279, 2, 7758}},
      {"kraken_x44_foc", {5.01, 329, 2, 7368}},
      {"falcon_500", {4.69, 257, 1.5, 6380}},
      {"falcon_500_foc", {5.84, 304, 1.5, 6080}},
      {"neo", {2.6, 105, 1.8, 5676}},
      {"neo_550", {0.97, 100, 1.4, 11000}},
      {"neo_vortex", {3.60, 211, 3.6, 6784}},
      {"minion", {3.17, 211, 2, 7704}},
  };
  return presets;
}

Motor parseMotor(const json& j, const std::string& path) {
  const Node n(j, path,
               {"type", "stall_torque", "stall_current", "free_current", "free_speed",
                "nominal_voltage", "count", "gear_ratio", "drum_radius", "efficiency",
                "rotor_inertia", "bus_voltage", "max_voltage", "stator_current", "supply_current"});

  // A preset replaces the datasheet fields, so those are not read when "type" is given.
  double torque, stall, free, speed, volts;
  if (n.has("type")) {
    const auto it = motorPresets().find(n.str("type"));
    if (it == motorPresets().end()) {
      std::string known;
      for (const auto& [k, _] : motorPresets()) {
        if (!known.empty()) {
          known += ", ";
        }
        known += k;
      }
      fail(n.at("type"), "unknown motor '" + n.str("type") + "' (known: " + known + ")");
    }

    // Presets are 12 V values, with the speed in rpm.
    const MotorPreset& p = it->second;
    torque = p.stall_torque;
    stall = p.stall_current;
    free = p.free_current;
    speed = p.free_rpm * 2 * std::numbers::pi / 60;
    volts = 12;
  } else {
    torque = n.num("stall_torque");
    stall = n.num("stall_current");
    free = n.num("free_current", 0);
    speed = n.num("free_speed");
    volts = n.num("nominal_voltage", 12);
  }

  Motor m;
  m.kt = torque / stall;
  m.resistance = volts / stall;
  m.kv = speed / (volts - m.resistance * free);

  const double count = n.num("count", 1);
  m.count = static_cast<int>(count);
  if (m.count != count || m.count < 1) {
    fail(n.at("count"), "expected a positive integer");
  }

  // Gearing in motor radians per joint unit. A drum radius converts it to metres.
  m.gearing = n.num("gear_ratio", 1);
  if (n.has("drum_radius")) {
    if (n.num("drum_radius") <= 0) {
      fail(n.at("drum_radius"), "must be > 0");
    }
    m.gearing /= n.num("drum_radius");
  }

  m.efficiency = n.num("efficiency", 1);
  m.rotor_inertia = n.num("rotor_inertia", 0);
  m.bus_voltage = n.num("bus_voltage", 12);
  m.max_voltage = n.num("max_voltage", m.bus_voltage);
  m.max_stator_current = n.num("stator_current", kInf);
  m.max_supply_current = n.num("supply_current", kInf);
  return m;
}

Mat3 parseInertia(const json& j, const std::string& path) {
  if (!j.is_array() || (j.size() != 3 && j.size() != 6)) {
    fail(path, "expected [ixx, iyy, izz] or [ixx, iyy, izz, ixy, ixz, iyz]");
  }

  // With 3 values, the products of inertia are zero.
  double v[6] = {};
  for (size_t i = 0; i < j.size(); ++i) {
    v[i] = Node::number(j[i], path);
  }

  // A real body cannot have a negative principal moment of inertia.
  Mat3 I;
  I << v[0], v[3], v[4],
      v[3], v[1], v[5],
      v[4], v[5], v[2];
  if (Eigen::SelfAdjointEigenSolver<Mat3>(I).eigenvalues().minCoeff() < -1e-12) {
    fail(path, "inertia must be positive semi-definite");
  }
  return I;
}

void parseStages(const json& list, RobotModel& model) {
  std::map<std::string, int> index;
  for (size_t i = 0; i < array(list, "stages").size(); ++i) {
    std::string path = "stages[" + std::to_string(i) + "]";
    const Node n(list[i], path,
                 {"name", "type", "parent", "origin", "axis", "limits", "motor", "follow", "mass",
                  "com", "inertia", "collision", "visual"});

    Stage s;
    s.name = n.str("name");
    if (s.name == "base" || s.name == "world" || s.name.find('/') != std::string::npos) {
      fail(n.at("name"), "'" + s.name + "' is reserved or contains '/'");
    }
    if (index.count(s.name)) {
      fail(n.at("name"), "duplicate stage name '" + s.name + "'");
    }

    const std::string type = n.str("type");
    if (type == "linear") {
      s.type = JointType::Linear;
    } else if (type == "rotational") {
      s.type = JointType::Rotational;
    } else {
      fail(n.at("type"), "expected 'linear' or 'rotational'");
    }

    // Set the parent: the previous stage, or the one named.
    auto stageNamed = [&](const std::string& name, const std::string& where) {
      const auto it = index.find(name);
      if (it == index.end()) {
        fail(where, "no earlier stage named '" + name + "'");
      }
      return it->second;
    };
    s.parent = static_cast<int>(i) - 1;
    if (n.has("parent")) {
      const std::string parent = n.str("parent");
      if (parent == "base") {
        s.parent = -1;
      } else {
        s.parent = stageNamed(parent, n.at("parent"));
      }
    }

    s.origin = n.pose("origin");
    s.axis = n.vec3("axis");
    s.mass = n.num("mass", 0);
    s.com = n.vec3("com", Vec3::Zero());
    if (n.has("inertia")) {
      s.inertia = parseInertia(n.raw("inertia"), n.at("inertia"));
    }
    if (n.has("collision")) {
      s.shapes = parseShapes(n.raw("collision"), n.at("collision"));
    }

    if (n.has("follow")) {
      if (n.has("limits") || n.has("motor")) {
        fail(path, "a stage with 'follow' cannot have its own limits or motor");
      }

      const Node f(n.raw("follow"), n.at("follow"), {"stage", "ratio", "offset"});
      const Stage& leader = model.stages[stageNamed(f.str("stage"), f.at("stage"))];

      // Express this stage in terms of the leader's joint.
      const double ratio = f.num("ratio", 1);
      s.dof = leader.dof;
      s.ratio = ratio * leader.ratio;
      s.offset = ratio * leader.offset + f.num("offset", 0);
    } else {
      const Node l(n.raw("limits"), n.at("limits"),
                   {"position", "velocity", "acceleration", "jerk"});

      const json& range = l.raw("position");
      if (!range.is_array() || range.size() != 2) {
        fail(l.at("position"), "expected [min, max]");
      }

      Dof d;
      d.name = s.name;
      d.limits.lower = Node::number(range[0], l.at("position"));
      d.limits.upper = Node::number(range[1], l.at("position"));
      d.limits.velocity = l.num("velocity");
      d.limits.acceleration = l.num("acceleration");
      d.limits.jerk = l.num("jerk", kInf);

      if (n.has("motor")) {
        d.motor = parseMotor(n.raw("motor"), n.at("motor"));
      }
      s.dof = model.numDofs();
      model.dofs.push_back(d);
    }

    index[s.name] = static_cast<int>(i);
    model.stages.push_back(std::move(s));
  }
}

struct ShapeId {
  int body, shape;
  auto operator<=>(const ShapeId&) const = default;
};

void parseCollision(const json& root, RobotModel& model) {
  static const json empty = json::object();
  const json& section = root.contains("collision") ? root["collision"] : empty;
  const Node n(section, "collision",
               {"margin", "default", "ignore", "pairs"});
  const double margin = n.num("margin", 0.01);
  const std::string mode = n.str("default", "all");
  if (mode != "all" && mode != "none") {
    fail(n.at("default"), "expected 'all' or 'none'");
  }

  std::vector<ShapeId> ids;
  for (int b = 0; b <= static_cast<int>(model.stages.size()); ++b) {
    for (int s = 0; s < static_cast<int>(model.shapesOf(b).size()); ++s) {
      ids.push_back({b, s});
    }
  }
  const auto isWorld = [&](const ShapeId& id) {
    return model.shapesOf(id.body)[id.shape].obstacle;
  };

  // A selector is "stage", "stage/shape", "base[/shape]" or "world[/obstacle]".
  auto select = [&](const json& j, const std::string& path) {
    // Split "body/shape". Without a slash it means every shape.
    const std::string text = Node::string(j, path);
    const auto slash = text.find('/');
    const std::string body = text.substr(0, slash);
    const bool whole_body = slash == std::string::npos;
    const std::string shape = whole_body ? "" : text.substr(slash + 1);

    std::vector<ShapeId> out;
    for (const ShapeId& id : ids) {
      const std::string owner = isWorld(id) ? "world" : model.bodyName(id.body);
      const std::string& name = model.shapesOf(id.body)[id.shape].name;
      if (owner == body && (whole_body || name == shape)) {
        out.push_back(id);
      }
    }
    if (out.empty()) {
      fail(path, "'" + text + "' matches no collision shape");
    }
    return out;
  };

  // Sort the two ids, so (a, b) and (b, a) are the same key.
  auto ordered = [](ShapeId a, ShapeId b) {
    if (b < a) {
      std::swap(a, b);
    }
    return std::pair{a, b};
  };

  // "all": start with every pair on different bodies. "none": start empty.
  std::map<std::pair<ShapeId, ShapeId>, double> pairs;
  if (mode == "all") {
    // Stages joined by a joint are included: they can fold into each other.
    for (const ShapeId& a : ids) {
      for (const ShapeId& b : ids) {
        if (!(a < b) || a.body == b.body) {
          continue;
        }
        pairs[{a, b}] = margin;
      }
    }
  }

  if (n.has("ignore")) {
    const json list = array(n.raw("ignore"), n.at("ignore"));
    for (size_t i = 0; i < list.size(); ++i) {
      const std::string at = n.at("ignore") + "[" + std::to_string(i) + "]";
      if (!list[i].is_array() || list[i].size() != 2) {
        fail(at, "expected a pair of names");
      }

      // Erase every combination of the shapes matched by the two names.
      for (const ShapeId& a : select(list[i][0], at)) {
        for (const ShapeId& b : select(list[i][1], at)) {
          pairs.erase(ordered(a, b));
        }
      }
    }
  }

  // Add the listed pairs, or replace their margin.
  if (n.has("pairs")) {
    const json list = array(n.raw("pairs"), n.at("pairs"));
    for (size_t i = 0; i < list.size(); ++i) {
      const Node p(list[i], n.at("pairs") + "[" + std::to_string(i) + "]", {"a", "b", "margin"});
      for (const ShapeId& a : select(p.raw("a"), p.at("a"))) {
        for (const ShapeId& b : select(p.raw("b"), p.at("b"))) {
          if (a.body == b.body) {
            fail(p.path(), "both sides are on the same rigid body");
          }
          pairs[ordered(a, b)] = p.num("margin", margin);
        }
      }
    }
  }

  for (const auto& [key, pair_margin] : pairs) {
    const auto& [a, b] = key;
    model.pairs.push_back({a.body, a.shape, b.body, b.shape, pair_margin});
  }
}

int integer(const Node& n, const char* key, int fallback, int min) {
  const double v = n.num(key, fallback);
  if (v != std::floor(v) || v < min || v > 1e6) {
    fail(n.at(key), "expected an integer >= " + std::to_string(min));
  }
  return static_cast<int>(v);
}

PlannerOptions parseOptions(const json& j) {
  const Node n(j, "planner",
               {"segments", "max_time", "smoothness", "max_seeds", "max_iterations",
                "limit_headroom", "random_seed"});
  PlannerOptions o;
  o.segments = integer(n, "segments", o.segments, 8);
  o.max_time = n.num("max_time", o.max_time);
  o.smoothness = n.num("smoothness", o.smoothness);
  o.max_seeds = integer(n, "max_seeds", o.max_seeds, 1);
  o.max_iterations = integer(n, "max_iterations", o.max_iterations, 1);
  o.limit_headroom = n.num("limit_headroom", o.limit_headroom);
  o.random_seed = static_cast<unsigned>(integer(n, "random_seed", 1, 0));
  return o;
}

}  // namespace

Config parseConfig(const std::string& text) {
  json root;
  try {
    root = json::parse(text, nullptr, true, /*ignore_comments=*/true);
  } catch (const json::parse_error& e) {
    throw std::invalid_argument(std::string("config is not valid JSON: ") + e.what());
  }
  const Node n(root, "config",
               {"name", "gravity", "base", "obstacles", "stages", "collision", "planner"});

  Config c;
  c.model.name = n.str("name", "robot");
  c.model.gravity = n.vec3("gravity", c.model.gravity);

  // Neither the base nor the obstacles move, so both are stored on body 0.
  if (n.has("base")) {
    const Node b(n.raw("base"), "base", {"collision", "visual"});
    if (b.has("collision")) {
      c.model.base_shapes = parseShapes(b.raw("collision"), "base.collision");
    }
  }
  if (n.has("obstacles")) {
    for (Shape& s : parseShapes(n.raw("obstacles"), "obstacles")) {
      s.obstacle = true;
      c.model.base_shapes.push_back(std::move(s));
    }
  }

  parseStages(n.raw("stages"), c.model);
  parseCollision(root, c.model);
  if (n.has("planner")) {
    c.options = parseOptions(n.raw("planner"));
  }

  // Validate the model and precompute its pair rates.
  c.model.finalize();
  return c;
}

Config loadConfigFile(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    throw std::invalid_argument("cannot open config file: " + path);
  }
  std::stringstream ss;
  ss << in.rdbuf();
  return parseConfig(ss.str());
}

}  // namespace trajopt
