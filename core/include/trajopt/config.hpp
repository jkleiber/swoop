#pragma once
#include <string>

#include "trajopt/model.hpp"
#include "trajopt/planner.hpp"

namespace trajopt {

struct Config {
  RobotModel model;
  PlannerOptions options;
};

/// Parses the JSON arm configuration described in docs/configuration.md.
/// Throws std::invalid_argument naming the offending field.
Config parseConfig(const std::string& json);
Config loadConfigFile(const std::string& path);

}  // namespace trajopt
