#include <gtest/gtest.h>

#include <algorithm>
#include <numbers>
#include <stdexcept>

#include "swoop/config.hpp"

using namespace swoop;

namespace {

const std::string kLimits = R"("limits":{"position":[-1,1],"velocity":1,"acceleration":1})";
std::string arm(const std::string& collision, const std::string& extra = "") {
  const std::string shape = R"("collision":[{"name":"s","type":"sphere","radius":0.1}])";
  auto stage = [&](const char* name) {
    return std::string(R"({"name":")") + name +
           R"(","type":"rotational","axis":[0,1,0],"origin":{"xyz":[0,0,1]},)" + kLimits + "," +
           shape + "}";
  };
  return R"({"base":{"collision":[{"name":"s","type":"sphere","radius":0.1}]},)"
         R"("obstacles":[{"name":"wall","type":"box","size":[1,1,1]}],"stages":[)" +
         stage("a") + "," + stage("b") + "," + stage("c") + "]" + extra +
         (collision.empty() ? "" : ",\"collision\":" + collision) + "}";
}
std::vector<std::string> pairNames(const std::string& json) {
  const RobotModel model = parseConfig(json).model;
  std::vector<std::string> out;
  for (size_t i = 0; i < model.pairs.size(); ++i) {
    out.push_back(model.pairName(i));
  }
  return out;
}
void expectError(const std::string& json, const std::string& fragment) {
  try {
    parseConfig(json);
    FAIL() << "expected an error containing: " << fragment;
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string(error.what()).find(fragment), std::string::npos) << error.what();
  }
}

}  // namespace

TEST(Config, EveryPairIsCheckedByDefault) {
  // Four bodies, including those joined by a joint, and the wall against each stage.
  const auto names = pairNames(arm(""));
  EXPECT_EQ(names.size(), 6u + 3u);
  EXPECT_NE(std::find(names.begin(), names.end(), "a/s and b/s"), names.end());
}

TEST(Config, IgnoreAndExplicitPairs) {
  EXPECT_EQ(pairNames(arm(R"({"ignore":[["a","c"],["world","a/s"]]})")).size(), 7u);
  const auto only = pairNames(arm(R"({"default":"none","pairs":[{"a":"c","b":"world/wall"}]})"));
  ASSERT_EQ(only.size(), 1u);
  EXPECT_EQ(only[0], "world/wall and c/s");
  const auto model =
      parseConfig(arm(R"({"margin":0.05,"pairs":[{"a":"a","b":"b","margin":0.2}]})")).model;
  ASSERT_EQ(model.pairs.size(), 9u);
  int custom = 0;
  for (const auto& pair : model.pairs) {
    custom += pair.margin == 0.2;
  }
  EXPECT_EQ(custom, 1);
}

TEST(Config, MistakesAreReportedByField) {
  expectError(arm(R"({"ignore":[["a","typo"]]})"), "'typo' matches no collision shape");
  expectError(arm(R"({"margn":0.1})"), "collision.margn: unknown field");
  expectError("{\"stages\":[{\"name\":\"a\",\"type\":\"rotational\",\"axis\":[0,0,1]}]}",
              "stages[0].limits: required field is missing");
  expectError("{ nope", "not valid JSON");
  expectError(R"({"stages":[]})", "no stages");
}

TEST(Config, NumbersTooLargeForADoubleAreReported) {
  expectError(R"({"gravity":[0,0,1e999],"stages":[]})", "not valid JSON");
}

TEST(Config, MotorCountMustBeASmallWholeNumber) {
  auto with_count = [](const std::string& count) {
    return R"({"stages":[{"name":"a","type":"linear","axis":[0,0,1],)" + kLimits +
           R"(,"motor":{"type":"neo","count":)" + count + "}}]}";
  };
  EXPECT_EQ(parseConfig(with_count("2")).model.dofs[0].motor->count, 2);
  for (const char* count : {"0", "1.5", "1e10", "-1"}) {
    expectError(with_count(count), "stages[0].motor.count: expected a whole number from 1");
  }
}

TEST(Config, ShapesRejectFieldsOfOtherTypes) {
  auto obstacle = [](const std::string& fields) {
    return R"({"obstacles":[{)" + fields + R"(}],"stages":[]})";
  };
  expectError(obstacle(R"("type":"sphere","radius":0.1,"origin":{"xyz":[1,0,0]})"),
              "obstacles[0].origin: does not apply to a sphere");
  expectError(
      obstacle(R"("type":"capsule","radius":0.1,"from":[0,0,0],"to":[1,0,0],"size":[1,1,1])"),
      "obstacles[0].size: does not apply to a capsule");
  expectError(obstacle(R"("type":"box","size":[1,1,1],"center":[1,0,0])"),
              "obstacles[0].center: does not apply to a box");
}

TEST(Config, NamesMustBePrintable) {
  const std::string start = R"({"stages":[{"type":"linear","axis":[0,0,1],)" + kLimits;
  expectError(start + R"(,"name":""}]})", "stages[0].name: a name cannot be empty");
  expectError(start + R"(,"name":"up\nper"}]})", "stages[0].name: a name cannot be empty");
  expectError(R"({"obstacles":[{"name":"\t","type":"box","size":[1,1,1]}],"stages":[]})",
              "obstacles[0].name: a name cannot be empty");
}

TEST(Config, MotorPresetMatchesDatasheet) {
  const Motor motor =
      *loadConfigFile(std::string(ROBOTS_DIR) + "/elevator_arm.json").model.dofs[1].motor;
  const double stall_torque = motor.max_voltage / motor.resistance * motor.torque_constant;
  EXPECT_NEAR(stall_torque, 7.09, 1e-9);

  // At free speed the motor draws its free current.
  EXPECT_NEAR((12 - 6000 * 2 * std::numbers::pi / 60 / motor.velocity_constant) / motor.resistance,
              2.0, 1e-9);
}
