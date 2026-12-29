#pragma once
#include <string>

#include "swoop/model.hpp"
#include "swoop/planner.hpp"

namespace swoop {

struct Config {
  RobotModel model;
  PlannerOptions options;
};

/// Parses the JSON arm configuration described in docs/configuration.md.
/// Throws std::invalid_argument naming the offending field.
Config parseConfig(const std::string& json_text);
Config loadConfigFile(const std::string& path);

}  // namespace swoop
