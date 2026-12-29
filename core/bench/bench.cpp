// Plans random collision-free moves and reports latency and success rate.
//   swoop_bench <config.json> [count] [max_time_seconds]
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "swoop/config.hpp"

using namespace swoop;

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <config.json> [count] [max_time]\n", argv[0]);
    return 2;
  }
  try {
    Config config = loadConfigFile(argv[1]);
    const int count = argc > 2 ? std::atoi(argv[2]) : 500;
    if (argc > 3) {
      config.options.max_time = std::atof(argv[3]);
    }
    const Planner planner(config.model, config.options);
    const RobotModel& model = planner.model();

    std::mt19937 rng(42);  // a fixed seed, so that every run plans the same moves
    std::uniform_real_distribution<double> unit(0, 1);
    auto free_pose = [&] {
      VecX pose(model.numDofs());
      do {
        for (int joint = 0; joint < model.numDofs(); ++joint) {
          const Limits& limits = model.dofs[joint].limits;
          pose[joint] = limits.lower + unit(rng) * (limits.upper - limits.lower);
        }
      } while (!model.contacts(pose).empty());
      return pose;
    };

    std::map<std::string, int> outcomes;
    std::vector<double> direct, seeded;
    double duration = 0;
    long iterations = 0;
    for (int i = 0; i < count; ++i) {
      const VecX start = free_pose();
      const VecX goal = free_pose();
      const PlanResult result = planner.plan({.start_position = start, .goal_position = goal});

      const std::string outcome = result.ok() ? "success" : result.message;
      ++outcomes[outcome];
      iterations += result.iterations;

      // Time moves that needed an RRT search separately.
      const double milliseconds = result.solve_time * 1e3;
      if (result.seeds > 1) {
        seeded.push_back(milliseconds);
      } else {
        direct.push_back(milliseconds);
      }

      if (result.ok()) {
        duration += result.trajectory.duration();
      }
    }

    auto report = [](const char* name, std::vector<double> times) {
      if (times.empty()) {
        return;
      }

      std::sort(times.begin(), times.end());
      auto percentile = [&](double fraction) {
        return times[static_cast<size_t>(fraction * (times.size() - 1))];
      };
      std::printf("%-16s n=%-5zu p50 %7.2f ms   p95 %7.2f ms   max %7.2f ms\n", name, times.size(),
                  percentile(0.5), percentile(0.95), times.back());
    };

    std::printf("%s: %d joints, %zu collision pairs\n", model.name.c_str(), model.numDofs(),
                model.pairs.size());
    report("direct", direct);
    report("obstructed", seeded);
    std::printf("mean trajectory %.3f s, mean iterations %.0f\n",
                duration / std::max(1, outcomes["success"]), double(iterations) / count);

    for (const auto& [message, occurrences] : outcomes) {
      std::printf("  %4d  %s\n", occurrences, message.c_str());
    }
  } catch (const std::exception& error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
}
