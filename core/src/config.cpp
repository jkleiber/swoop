#include "swoop/config.hpp"

#include <fstream>
#include <initializer_list>
#include <map>
#include <nlohmann/json.hpp>
#include <numbers>
#include <set>
#include <sstream>
#include <stdexcept>

namespace swoop {
namespace {

using nlohmann::json;

[[noreturn]] void fail(const std::string& where, const std::string& what) {
  throw std::invalid_argument(where + ": " + what);
}

// A JSON object plus its path, so every error names the exact field. Unknown
// keys are rejected: a misspelled limit must not be silently ignored.
class Node {
 public:
  Node(const json& value, std::string path, std::initializer_list<const char*> allowed)
      : value_(value),
        path_(std::move(path)) {
    if (!value.is_object()) {
      fail(path_, "expected an object");
    }

    const std::set<std::string> known(allowed.begin(), allowed.end());
    for (const auto& [key, _] : value.items()) {
      if (!known.count(key)) {
        fail(path_ + "." + key, "unknown field");
      }
    }
  }

  // has(): is the field present. at(): its full path, for error messages.
  bool has(const char* key) const { return value_.contains(key); }
  std::string at(const char* key) const { return path_ + "." + key; }
  const std::string& path() const { return path_; }
  const json& raw(const char* key) const {
    if (!has(key)) {
      fail(at(key), "required field is missing");
    }
    return value_.at(key);
  }

  // Typed getters. They fail with the field's path if the type is wrong.
  double num(const char* key) const { return number(raw(key), at(key)); }
  double num(const char* key, double fallback) const { return has(key) ? num(key) : fallback; }
  std::string str(const char* key) const { return string(raw(key), at(key)); }
  std::string str(const char* key, const std::string& fallback) const {
    return has(key) ? str(key) : fallback;
  }
  Vec3 vec3(const char* key, const Vec3& fallback) const {
    return has(key) ? toVec3(raw(key), at(key)) : fallback;
  }
  Vec3 vec3(const char* key) const { return toVec3(raw(key), at(key)); }
  Pose pose(const char* key) const {
    Pose pose;
    if (!has(key)) {
      return pose;
    }
    const Node node(raw(key), at(key), {"xyz", "rpy"});
    pose.translation = node.vec3("xyz", Vec3::Zero());
    pose.rotation = rpyToMatrix(node.vec3("rpy", Vec3::Zero()));
    return pose;
  }

  static double number(const json& value, const std::string& path) {
    if (!value.is_number()) {
      fail(path, "expected a number");
    }
    return value.get<double>();
  }
  static std::string string(const json& value, const std::string& path) {
    if (!value.is_string()) {
      fail(path, "expected a string");
    }
    return value.get<std::string>();
  }
  static Vec3 toVec3(const json& value, const std::string& path) {
    if (!value.is_array() || value.size() != 3) {
      fail(path, "expected an array of 3 numbers");
    }
    return {number(value[0], path), number(value[1], path), number(value[2], path)};
  }

 private:
  const json& value_;
  std::string path_;
};

const json& array(const json& value, const std::string& path) {
  if (!value.is_array()) {
    fail(path, "expected an array");
  }
  return value;
}

std::vector<Shape> parseShapes(const json& value, const std::string& path) {
  std::vector<Shape> out;
  std::set<std::string> names;
  for (size_t i = 0; i < array(value, path).size(); ++i) {
    const std::string item_path = path + "[" + std::to_string(i) + "]";
    const Node node(value[i], item_path,
                    {"name", "type", "radius", "center", "from", "to", "size", "origin"});
    const std::string name = node.str("name", "shape" + std::to_string(i));
    const std::string type = node.str("type");
    if (!names.insert(name).second) {
      fail(item_path, "duplicate shape name '" + name + "'");
    }

    if (type == "sphere") {
      out.push_back(Shape::sphere(name, node.vec3("center", Vec3::Zero()), node.num("radius")));
    } else if (type == "capsule") {
      out.push_back(Shape::capsule(name, node.vec3("from"), node.vec3("to"), node.num("radius")));
    } else if (type == "box") {
      out.push_back(Shape::box(name, node.vec3("size"), node.pose("origin")));
      out.back().radius = node.num("radius", 0);
    } else {
      fail(node.at("type"), "unknown shape '" + type + "' (sphere, capsule or box)");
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
      {"kraken_x60", {7.09, 366, 2, 6000}},   {"kraken_x60_foc", {9.37, 483, 2, 5800}},
      {"kraken_x44", {4.11, 279, 2, 7758}},   {"kraken_x44_foc", {5.01, 329, 2, 7368}},
      {"falcon_500", {4.69, 257, 1.5, 6380}}, {"falcon_500_foc", {5.84, 304, 1.5, 6080}},
      {"neo", {2.6, 105, 1.8, 5676}},         {"neo_550", {0.97, 100, 1.4, 11000}},
      {"neo_vortex", {3.60, 211, 3.6, 6784}}, {"minion", {3.17, 211, 2, 7704}},
  };
  return presets;
}

Motor parseMotor(const json& value, const std::string& path) {
  const Node node(
      value, path,
      {"type", "stall_torque", "stall_current", "free_current", "free_speed", "nominal_voltage",
       "count", "gear_ratio", "drum_radius", "efficiency", "rotor_inertia", "bus_voltage",
       "max_voltage", "stator_current", "supply_current"});

  // A preset replaces the datasheet fields, so those are not read when "type" is given.
  double torque, stall, free, speed, volts;
  if (node.has("type")) {
    const auto entry = motorPresets().find(node.str("type"));
    if (entry == motorPresets().end()) {
      std::string known;
      for (const auto& [name, _] : motorPresets()) {
        if (!known.empty()) {
          known += ", ";
        }
        known += name;
      }
      fail(node.at("type"), "unknown motor '" + node.str("type") + "' (known: " + known + ")");
    }

    // Presets are 12 V values, with the speed in rpm.
    const MotorPreset& preset = entry->second;
    torque = preset.stall_torque;
    stall = preset.stall_current;
    free = preset.free_current;
    speed = preset.free_rpm * 2 * std::numbers::pi / 60;
    volts = 12;
  } else {
    torque = node.num("stall_torque");
    stall = node.num("stall_current");
    free = node.num("free_current", 0);
    speed = node.num("free_speed");
    volts = node.num("nominal_voltage", 12);
  }

  Motor motor;
  motor.torque_constant = torque / stall;
  motor.resistance = volts / stall;
  motor.velocity_constant = speed / (volts - motor.resistance * free);

  const double count = node.num("count", 1);
  motor.count = static_cast<int>(count);
  if (motor.count != count || motor.count < 1) {
    fail(node.at("count"), "expected a positive integer");
  }

  // Gearing in motor radians per joint unit. A drum radius converts it to metres.
  motor.gearing = node.num("gear_ratio", 1);
  if (node.has("drum_radius")) {
    if (node.num("drum_radius") <= 0) {
      fail(node.at("drum_radius"), "must be > 0");
    }
    motor.gearing /= node.num("drum_radius");
  }

  motor.efficiency = node.num("efficiency", 1);
  motor.rotor_inertia = node.num("rotor_inertia", 0);
  motor.bus_voltage = node.num("bus_voltage", 12);
  motor.max_voltage = node.num("max_voltage", motor.bus_voltage);
  motor.max_stator_current = node.num("stator_current", kInf);
  motor.max_supply_current = node.num("supply_current", kInf);
  return motor;
}

Mat3 parseInertia(const json& value, const std::string& path) {
  if (!value.is_array() || (value.size() != 3 && value.size() != 6)) {
    fail(path, "expected [ixx, iyy, izz] or [ixx, iyy, izz, ixy, ixz, iyz]");
  }

  // With 3 values, the products of inertia are zero.
  double moments[6] = {};
  for (size_t i = 0; i < value.size(); ++i) {
    moments[i] = Node::number(value[i], path);
  }

  // A real body cannot have a negative principal moment of inertia.
  Mat3 inertia;
  inertia << moments[0], moments[3], moments[4], moments[3], moments[1], moments[5], moments[4],
      moments[5], moments[2];
  if (Eigen::SelfAdjointEigenSolver<Mat3>(inertia).eigenvalues().minCoeff() < -1e-12) {
    fail(path, "inertia must be positive semi-definite");
  }
  return inertia;
}

void parseStages(const json& list, RobotModel& model) {
  std::map<std::string, int> index;
  for (size_t i = 0; i < array(list, "stages").size(); ++i) {
    std::string path = "stages[" + std::to_string(i) + "]";
    const Node node(list[i], path,
                    {"name", "type", "parent", "origin", "axis", "limits", "motor", "follow",
                     "mass", "com", "inertia", "collision", "visual"});

    Stage stage;
    stage.name = node.str("name");
    if (stage.name == "base" || stage.name == "world" ||
        stage.name.find('/') != std::string::npos) {
      fail(node.at("name"), "'" + stage.name + "' is reserved or contains '/'");
    }
    if (index.count(stage.name)) {
      fail(node.at("name"), "duplicate stage name '" + stage.name + "'");
    }

    const std::string type = node.str("type");
    if (type == "linear") {
      stage.type = JointType::Linear;
    } else if (type == "rotational") {
      stage.type = JointType::Rotational;
    } else {
      fail(node.at("type"), "expected 'linear' or 'rotational'");
    }

    // Set the parent: the previous stage, or the one named.
    auto stage_named = [&](const std::string& name, const std::string& where) {
      const auto entry = index.find(name);
      if (entry == index.end()) {
        fail(where, "no earlier stage named '" + name + "'");
      }
      return entry->second;
    };
    stage.parent = static_cast<int>(i) - 1;
    if (node.has("parent")) {
      const std::string parent = node.str("parent");
      if (parent == "base") {
        stage.parent = -1;
      } else {
        stage.parent = stage_named(parent, node.at("parent"));
      }
    }

    stage.origin = node.pose("origin");
    stage.axis = node.vec3("axis");
    stage.mass = node.num("mass", 0);
    stage.com = node.vec3("com", Vec3::Zero());
    if (node.has("inertia")) {
      stage.inertia = parseInertia(node.raw("inertia"), node.at("inertia"));
    }
    if (node.has("collision")) {
      stage.shapes = parseShapes(node.raw("collision"), node.at("collision"));
    }

    if (node.has("follow")) {
      if (node.has("limits") || node.has("motor")) {
        fail(path, "a stage with 'follow' cannot have its own limits or motor");
      }

      const Node follow(node.raw("follow"), node.at("follow"), {"stage", "ratio", "offset"});
      const Stage& leader = model.stages[stage_named(follow.str("stage"), follow.at("stage"))];

      // Express this stage in terms of the leader's joint.
      const double ratio = follow.num("ratio", 1);
      stage.dof = leader.dof;
      stage.ratio = ratio * leader.ratio;
      stage.offset = ratio * leader.offset + follow.num("offset", 0);
    } else {
      const Node limits(node.raw("limits"), node.at("limits"),
                        {"position", "velocity", "acceleration", "jerk"});

      const json& range = limits.raw("position");
      if (!range.is_array() || range.size() != 2) {
        fail(limits.at("position"), "expected [min, max]");
      }

      Dof dof;
      dof.name = stage.name;
      dof.limits.lower = Node::number(range[0], limits.at("position"));
      dof.limits.upper = Node::number(range[1], limits.at("position"));
      dof.limits.velocity = limits.num("velocity");
      dof.limits.acceleration = limits.num("acceleration");
      dof.limits.jerk = limits.num("jerk", kInf);

      if (node.has("motor")) {
        dof.motor = parseMotor(node.raw("motor"), node.at("motor"));
      }
      stage.dof = model.numDofs();
      model.dofs.push_back(dof);
    }

    index[stage.name] = static_cast<int>(i);
    model.stages.push_back(std::move(stage));
  }
}

struct ShapeId {
  int body, shape;
  auto operator<=>(const ShapeId&) const = default;
};

void parseCollision(const json& root, RobotModel& model) {
  static const json empty = json::object();
  const json& section = root.contains("collision") ? root["collision"] : empty;
  const Node node(section, "collision", {"margin", "default", "ignore", "pairs"});
  const double margin = node.num("margin", 0.01);
  const std::string mode = node.str("default", "all");
  if (mode != "all" && mode != "none") {
    fail(node.at("default"), "expected 'all' or 'none'");
  }

  std::vector<ShapeId> ids;
  for (int body = 0; body <= static_cast<int>(model.stages.size()); ++body) {
    for (int shape = 0; shape < static_cast<int>(model.shapesOf(body).size()); ++shape) {
      ids.push_back({body, shape});
    }
  }
  const auto is_world = [&](const ShapeId& shape_id) {
    return model.shapesOf(shape_id.body)[shape_id.shape].obstacle;
  };

  // A selector is "stage", "stage/shape", "base[/shape]" or "world[/obstacle]".
  auto select = [&](const json& value, const std::string& path) {
    // Split "body/shape". Without a slash it means every shape.
    const std::string text = Node::string(value, path);
    const auto slash = text.find('/');
    const std::string body = text.substr(0, slash);
    const bool whole_body = slash == std::string::npos;
    const std::string shape = whole_body ? "" : text.substr(slash + 1);

    std::vector<ShapeId> out;
    for (const ShapeId& shape_id : ids) {
      const std::string owner = is_world(shape_id) ? "world" : model.bodyName(shape_id.body);
      const std::string& name = model.shapesOf(shape_id.body)[shape_id.shape].name;
      if (owner == body && (whole_body || name == shape)) {
        out.push_back(shape_id);
      }
    }
    if (out.empty()) {
      fail(path, "'" + text + "' matches no collision shape");
    }
    return out;
  };

  // Sort the two ids, so either order gives the same key.
  auto ordered = [](ShapeId first, ShapeId second) {
    if (second < first) {
      std::swap(first, second);
    }
    return std::pair{first, second};
  };

  // "all": start with every pair on different bodies. "none": start empty.
  std::map<std::pair<ShapeId, ShapeId>, double> pairs;
  if (mode == "all") {
    // Stages joined by a joint are included: they can fold into each other.
    for (const ShapeId& first : ids) {
      for (const ShapeId& second : ids) {
        if (!(first < second) || first.body == second.body) {
          continue;
        }
        pairs[{first, second}] = margin;
      }
    }
  }

  if (node.has("ignore")) {
    const json list = array(node.raw("ignore"), node.at("ignore"));
    for (size_t i = 0; i < list.size(); ++i) {
      const std::string item_path = node.at("ignore") + "[" + std::to_string(i) + "]";
      if (!list[i].is_array() || list[i].size() != 2) {
        fail(item_path, "expected a pair of names");
      }

      // Erase every combination of the shapes matched by the two names.
      for (const ShapeId& first : select(list[i][0], item_path)) {
        for (const ShapeId& second : select(list[i][1], item_path)) {
          pairs.erase(ordered(first, second));
        }
      }
    }
  }

  // Add the listed pairs, or replace their margin.
  if (node.has("pairs")) {
    const json list = array(node.raw("pairs"), node.at("pairs"));
    for (size_t i = 0; i < list.size(); ++i) {
      const Node rule(list[i], node.at("pairs") + "[" + std::to_string(i) + "]",
                      {"a", "b", "margin"});
      for (const ShapeId& first : select(rule.raw("a"), rule.at("a"))) {
        for (const ShapeId& second : select(rule.raw("b"), rule.at("b"))) {
          if (first.body == second.body) {
            fail(rule.path(), "both sides are on the same rigid body");
          }
          pairs[ordered(first, second)] = rule.num("margin", margin);
        }
      }
    }
  }

  for (const auto& [key, pair_margin] : pairs) {
    const auto& [first, second] = key;
    model.pairs.push_back({first.body, first.shape, second.body, second.shape, pair_margin});
  }
}

int integer(const Node& node, const char* key, int fallback, int min) {
  const double value = node.num(key, fallback);
  if (value != std::floor(value) || value < min || value > 1e6) {
    fail(node.at(key), "expected an integer >= " + std::to_string(min));
  }
  return static_cast<int>(value);
}

PlannerOptions parseOptions(const json& value) {
  const Node node(value, "planner",
                  {"segments", "max_time", "smoothness", "max_seeds", "max_iterations",
                   "limit_headroom", "random_seed"});
  PlannerOptions options;
  options.segments = integer(node, "segments", options.segments, 8);
  options.max_time = node.num("max_time", options.max_time);
  options.smoothness = node.num("smoothness", options.smoothness);
  options.max_seeds = integer(node, "max_seeds", options.max_seeds, 1);
  options.max_iterations = integer(node, "max_iterations", options.max_iterations, 1);
  options.limit_headroom = node.num("limit_headroom", options.limit_headroom);
  options.random_seed = static_cast<unsigned>(integer(node, "random_seed", 1, 0));
  return options;
}

}  // namespace

Config parseConfig(const std::string& text) {
  json root;
  try {
    root = json::parse(text, nullptr, true, /*ignore_comments=*/true);
  } catch (const json::parse_error& error) {
    throw std::invalid_argument(std::string("config is not valid JSON: ") + error.what());
  }
  const Node node(root, "config",
                  {"name", "gravity", "base", "obstacles", "stages", "collision", "planner"});

  Config config;
  config.model.name = node.str("name", "robot");
  config.model.gravity = node.vec3("gravity", config.model.gravity);

  // Neither the base nor the obstacles move, so both are stored on body 0.
  if (node.has("base")) {
    const Node base(node.raw("base"), "base", {"collision", "visual"});
    if (base.has("collision")) {
      config.model.base_shapes = parseShapes(base.raw("collision"), "base.collision");
    }
  }
  if (node.has("obstacles")) {
    for (Shape& shape : parseShapes(node.raw("obstacles"), "obstacles")) {
      shape.obstacle = true;
      config.model.base_shapes.push_back(std::move(shape));
    }
  }

  parseStages(node.raw("stages"), config.model);
  parseCollision(root, config.model);
  if (node.has("planner")) {
    config.options = parseOptions(node.raw("planner"));
  }

  // Validate the model and precompute its pair rates.
  config.model.finalize();
  return config;
}

Config loadConfigFile(const std::string& path) {
  std::ifstream file(path);
  if (!file) {
    throw std::invalid_argument("cannot open config file: " + path);
  }
  std::stringstream contents;
  contents << file.rdbuf();
  return parseConfig(contents.str());
}

}  // namespace swoop
