// Small robots shared by the tests.
#pragma once
#include <initializer_list>

#include "swoop/config.hpp"

namespace swoop {

inline VecX vec(std::initializer_list<double> values) {
  return Eigen::Map<const VecX>(values.begin(), static_cast<long>(values.size()));
}

// One linear joint: -5 to 5 m, 2 m/s, 4 m/s^2.
inline Planner singleJoint() {
  return Planner(parseConfig(R"({"stages":[{"name":"j","type":"linear","axis":[1,0,0],
    "limits":{"position":[-5,5],"velocity":2,"acceleration":4}}]})")
                     .model,
                 {.max_time = 10});
}

// A ball that slides along x, with a 1 mm thick wall at x = 0.
inline RobotModel ballAndWall() {
  return parseConfig(R"({"stages":[{"name":"ball","type":"linear","axis":[1,0,0],
    "limits":{"position":[-5,5],"velocity":100,"acceleration":10000},
    "collision":[{"name":"ball","type":"sphere","radius":0.01}]}],
    "obstacles":[{"name":"wall","type":"box","size":[0.001,1,1]}]})")
      .model;
}

}  // namespace swoop
