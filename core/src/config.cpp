#include "swoop/config.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <map>
#include <nlohmann/json.hpp>
#include <numbers>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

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

  const std::string& path() const { return path_; }
  std::string fieldPath(const char* key) const { return path_ + "." + key; }
  bool has(const char* key) const { return value_.contains(key); }
  const json& raw(const char* key) const {
    if (!has(key)) {
      fail(fieldPath(key), "required field is missing");
    }
    return value_.at(key);
  }

  // Typed getters. They fail with the field's path if the type is wrong.
  double num(const char* key) const { return number(raw(key), fieldPath(key)); }
  double num(const char* key, double fallback) const { return has(key) ? num(key) : fallback; }
  std::string str(const char* key) const { return string(raw(key), fieldPath(key)); }
  std::string str(const char* key, const std::string& fallback) const {
    return has(key) ? str(key) : fallback;
  }
  Vec3 vec3(const char* key, const Vec3& fallback) const {
    return has(key) ? toVec3(raw(key), fieldPath(key)) : fallback;
  }
  Vec3 vec3(const char* key) const { return toVec3(raw(key), fieldPath(key)); }
  Pose pose(const char* key) const {
    Pose pose;
    if (!has(key)) {
      return pose;
    }
    const Node node(raw(key), fieldPath(key), {"xyz", "rpy"});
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

// Reads a whole number from `min` to a million.
int integer(const Node& node, const char* key, int fallback, int min) {
  constexpr int kMax = 1'000'000;
  const double value = node.num(key, fallback);
  if (value != std::floor(value) || value < min || value > kMax) {
    fail(node.fieldPath(key),
         "expected a whole number from " + std::to_string(min) + " to " + std::to_string(kMax));
  }
  return static_cast<int>(value);
}

const json& array(const json& value, const std::string& path) {
  if (!value.is_array()) {
    fail(path, "expected an array");
  }
  return value;
}

// Reads a stage or shape name. The Java binding separates names with line breaks, and names appear
// in messages, so control characters are refused.
std::string parseName(const std::string& name, const std::string& path) {
  const bool has_control = std::any_of(name.begin(), name.end(), [](unsigned char character) {
    return std::iscntrl(character) != 0;
  });
  if (name.empty() || has_control) {
    fail(path, "a name cannot be empty or contain line breaks or other control characters");
  }
  return name;
}

// Without this, a sphere with an `origin` would be accepted and left at the wrong place.
void rejectFields(const Node& node, const std::string& type,
                  std::initializer_list<const char*> fields) {
  for (const char* field : fields) {
    if (node.has(field)) {
      fail(node.fieldPath(field), "does not apply to a " + type);
    }
  }
}

std::vector<Shape> parseShapes(const json& value, const std::string& path) {
  std::vector<Shape> out;
  std::set<std::string> names;
  for (size_t i = 0; i < array(value, path).size(); ++i) {
    const std::string item_path = path + "[" + std::to_string(i) + "]";
    const Node node(value[i], item_path,
                    {"name", "type", "radius", "center", "from", "to", "size", "origin"});
    const std::string name =
        parseName(node.str("name", "shape" + std::to_string(i)), node.fieldPath("name"));
    const std::string type = node.str("type");
    if (!names.insert(name).second) {
      fail(item_path, "duplicate shape name '" + name + "'");
    }

    if (type == "sphere") {
      rejectFields(node, type, {"from", "to", "size", "origin"});
      out.push_back(Shape::sphere(name, node.vec3("center", Vec3::Zero()), node.num("radius")));
    } else if (type == "capsule") {
      rejectFields(node, type, {"center", "size", "origin"});
      out.push_back(Shape::capsule(name, node.vec3("from"), node.vec3("to"), node.num("radius")));
    } else if (type == "box") {
      rejectFields(node, type, {"center", "from", "to"});
      out.push_back(Shape::box(name, node.vec3("size"), node.pose("origin")));
      out.back().radius = node.num("radius", 0);
    } else {
      fail(node.fieldPath("type"), "unknown shape '" + type + "' (sphere, capsule or box)");
    }
  }
  return out;
}

// What a motor's datasheet says, in N*m, A, rad/s and V.
struct MotorDatasheet {
  double stall_torque, stall_current, free_current, free_speed, nominal_voltage;
};

// WPILib's DCMotor values, which are for 12 V and give the free speed in rpm.
const std::map<std::string, MotorDatasheet>& motorPresets() {
  auto preset = [](double stall_torque, double stall_current, double free_current,
                   double free_rpm) -> MotorDatasheet {
    return {stall_torque, stall_current, free_current, free_rpm * 2 * std::numbers::pi / 60, 12};
  };
  static const std::map<std::string, MotorDatasheet> presets = {
      {"kraken_x60", preset(7.09, 366, 2, 6000)},
      {"kraken_x60_foc", preset(9.37, 483, 2, 5800)},
      {"kraken_x44", preset(4.11, 279, 2, 7758)},
      {"kraken_x44_foc", preset(5.01, 329, 2, 7368)},
      {"falcon_500", preset(4.69, 257, 1.5, 6380)},
      {"falcon_500_foc", preset(5.84, 304, 1.5, 6080)},
      {"neo", preset(2.6, 105, 1.8, 5676)},
      {"neo_550", preset(0.97, 100, 1.4, 11000)},
      {"neo_vortex", preset(3.60, 211, 3.6, 6784)},
      {"minion", preset(3.17, 211, 2, 7704)},
  };
  return presets;
}

// A preset replaces the datasheet fields, so those are not read when "type" is given.
MotorDatasheet parseDatasheet(const Node& node) {
  if (!node.has("type")) {
    return {.stall_torque = node.num("stall_torque"),
            .stall_current = node.num("stall_current"),
            .free_current = node.num("free_current", 0),
            .free_speed = node.num("free_speed"),
            .nominal_voltage = node.num("nominal_voltage", 12)};
  }

  const std::string type = node.str("type");
  const auto entry = motorPresets().find(type);
  if (entry != motorPresets().end()) {
    return entry->second;
  }

  std::string known;
  for (const auto& [name, _] : motorPresets()) {
    if (!known.empty()) {
      known += ", ";
    }
    known += name;
  }
  fail(node.fieldPath("type"), "unknown motor '" + type + "' (known: " + known + ")");
}

Motor parseMotor(const json& value, const std::string& path) {
  const Node node(
      value, path,
      {"type", "stall_torque", "stall_current", "free_current", "free_speed", "nominal_voltage",
       "count", "gear_ratio", "drum_radius", "efficiency", "rotor_inertia", "bus_voltage",
       "max_voltage", "stator_current", "supply_current"});

  const MotorDatasheet datasheet = parseDatasheet(node);
  Motor motor;
  motor.torque_constant = datasheet.stall_torque / datasheet.stall_current;
  motor.resistance = datasheet.nominal_voltage / datasheet.stall_current;

  // At free speed, the resistance still drops a little of the voltage.
  motor.velocity_constant = datasheet.free_speed /
                            (datasheet.nominal_voltage - motor.resistance * datasheet.free_current);

  motor.count = integer(node, "count", 1, 1);

  // Gearing in motor radians per joint unit. A drum radius converts it to metres.
  motor.gearing = node.num("gear_ratio", 1);
  if (node.has("drum_radius")) {
    if (node.num("drum_radius") <= 0) {
      fail(node.fieldPath("drum_radius"), "must be > 0");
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
    stage.name = parseName(node.str("name"), node.fieldPath("name"));
    if (stage.name == "base" || stage.name == "world" ||
        stage.name.find('/') != std::string::npos) {
      fail(node.fieldPath("name"), "'" + stage.name + "' is reserved or contains '/'");
    }
    if (index.count(stage.name)) {
      fail(node.fieldPath("name"), "duplicate stage name '" + stage.name + "'");
    }

    const std::string type = node.str("type");
    if (type == "linear") {
      stage.type = JointType::Linear;
    } else if (type == "rotational") {
      stage.type = JointType::Rotational;
    } else {
      fail(node.fieldPath("type"), "expected 'linear' or 'rotational'");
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
        stage.parent = stage_named(parent, node.fieldPath("parent"));
      }
    }

    stage.origin = node.pose("origin");
    stage.axis = node.vec3("axis");
    stage.mass = node.num("mass", 0);
    stage.com = node.vec3("com", Vec3::Zero());
    if (node.has("inertia")) {
      stage.inertia = parseInertia(node.raw("inertia"), node.fieldPath("inertia"));
    }
    if (node.has("collision")) {
      stage.shapes = parseShapes(node.raw("collision"), node.fieldPath("collision"));
    }

    if (node.has("follow")) {
      if (node.has("limits") || node.has("motor")) {
        fail(path, "a stage with 'follow' cannot have its own limits or motor");
      }

      const Node follow(node.raw("follow"), node.fieldPath("follow"), {"stage", "ratio", "offset"});
      const Stage& leader =
          model.stages[stage_named(follow.str("stage"), follow.fieldPath("stage"))];

      // Express this stage in terms of the leader's joint.
      const double ratio = follow.num("ratio", 1);
      stage.dof = leader.dof;
      stage.ratio = ratio * leader.ratio;
      stage.offset = ratio * leader.offset + follow.num("offset", 0);
    } else {
      const Node limits(node.raw("limits"), node.fieldPath("limits"),
                        {"position", "velocity", "acceleration", "jerk"});

      const json& range = limits.raw("position");
      if (!range.is_array() || range.size() != 2) {
        fail(limits.fieldPath("position"), "expected [min, max]");
      }

      Dof dof;
      dof.name = stage.name;
      dof.limits.lower = Node::number(range[0], limits.fieldPath("position"));
      dof.limits.upper = Node::number(range[1], limits.fieldPath("position"));
      dof.limits.velocity = limits.num("velocity");
      dof.limits.acceleration = limits.num("acceleration");
      dof.limits.jerk = limits.num("jerk", kInf);

      if (node.has("motor")) {
        dof.motor = parseMotor(node.raw("motor"), node.fieldPath("motor"));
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

// The margin of every pair to check. The lower id comes first.
using PairMargins = std::map<std::pair<ShapeId, ShapeId>, double>;

std::pair<ShapeId, ShapeId> orderedPair(const ShapeId& first, const ShapeId& second) {
  if (second < first) {
    return {second, first};
  }
  return {first, second};
}

std::vector<ShapeId> allShapes(const RobotModel& model) {
  std::vector<ShapeId> out;
  for (int body = 0; body <= static_cast<int>(model.stages.size()); ++body) {
    for (int shape = 0; shape < static_cast<int>(model.shapesOf(body).size()); ++shape) {
      out.push_back({body, shape});
    }
  }
  return out;
}

// The shapes that a selector names: "stage", "stage/shape", "base[/shape]" or "world[/obstacle]".
std::vector<ShapeId> selectShapes(const RobotModel& model, const json& value,
                                  const std::string& path) {
  // Without a slash it means every shape.
  const std::string text = Node::string(value, path);
  const auto slash = text.find('/');
  const std::string wanted_owner = text.substr(0, slash);
  const bool whole_body = slash == std::string::npos;
  const std::string wanted_name = whole_body ? "" : text.substr(slash + 1);

  std::vector<ShapeId> out;
  for (const ShapeId& shape_id : allShapes(model)) {
    const Shape& shape = model.shapesOf(shape_id.body)[shape_id.shape];
    const std::string owner = shape.obstacle ? "world" : model.bodyName(shape_id.body);
    if (owner == wanted_owner && (whole_body || shape.name == wanted_name)) {
      out.push_back(shape_id);
    }
  }
  if (out.empty()) {
    fail(path, "'" + text + "' matches no collision shape");
  }
  return out;
}

// Every pair of shapes on different bodies. Stages joined by a joint are included: they can fold
// into each other.
PairMargins everyPair(const RobotModel& model, double margin) {
  const std::vector<ShapeId> shapes = allShapes(model);
  PairMargins out;
  for (const ShapeId& first : shapes) {
    for (const ShapeId& second : shapes) {
      if (first < second && first.body != second.body) {
        out[{first, second}] = margin;
      }
    }
  }
  return out;
}

// Applies the "ignore" rules: each removes every combination of the shapes its two names match.
void removeIgnored(const RobotModel& model, const json& list, const std::string& path,
                   PairMargins& pairs) {
  for (size_t i = 0; i < array(list, path).size(); ++i) {
    const std::string item_path = path + "[" + std::to_string(i) + "]";
    if (!list[i].is_array() || list[i].size() != 2) {
      fail(item_path, "expected a pair of names");
    }

    for (const ShapeId& first : selectShapes(model, list[i][0], item_path)) {
      for (const ShapeId& second : selectShapes(model, list[i][1], item_path)) {
        pairs.erase(orderedPair(first, second));
      }
    }
  }
}

// Applies the "pairs" rules, which add pairs or replace their margin.
void addListed(const RobotModel& model, const json& list, const std::string& path,
               double default_margin, PairMargins& pairs) {
  for (size_t i = 0; i < array(list, path).size(); ++i) {
    const Node rule(list[i], path + "[" + std::to_string(i) + "]", {"a", "b", "margin"});
    const double margin = rule.num("margin", default_margin);
    for (const ShapeId& first : selectShapes(model, rule.raw("a"), rule.fieldPath("a"))) {
      for (const ShapeId& second : selectShapes(model, rule.raw("b"), rule.fieldPath("b"))) {
        if (first.body == second.body) {
          fail(rule.path(), "both sides are on the same rigid body");
        }
        pairs[orderedPair(first, second)] = margin;
      }
    }
  }
}

void parseCollision(const json& root, RobotModel& model) {
  static const json empty = json::object();
  const json& section = root.contains("collision") ? root["collision"] : empty;
  const Node node(section, "collision", {"margin", "default", "ignore", "pairs"});
  const double margin = node.num("margin", 0.01);
  const std::string mode = node.str("default", "all");
  if (mode != "all" && mode != "none") {
    fail(node.fieldPath("default"), "expected 'all' or 'none'");
  }

  PairMargins pairs;
  if (mode == "all") {
    pairs = everyPair(model, margin);
  }
  if (node.has("ignore")) {
    removeIgnored(model, node.raw("ignore"), node.fieldPath("ignore"), pairs);
  }
  if (node.has("pairs")) {
    addListed(model, node.raw("pairs"), node.fieldPath("pairs"), margin, pairs);
  }

  for (const auto& [key, pair_margin] : pairs) {
    const auto& [first, second] = key;
    model.pairs.push_back({first.body, first.shape, second.body, second.shape, pair_margin});
  }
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

Config parseConfig(const std::string& json_text) {
  json root;
  try {
    root = json::parse(json_text, nullptr, true, /*ignore_comments=*/true);
  } catch (const json::exception& error) {  // a syntax error, or a number that overflows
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
