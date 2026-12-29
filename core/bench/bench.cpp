// Plans random collision-free moves and reports latency and success rate.
//   trajopt_bench <config.json> [count] [max_time_seconds]
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>

#include "trajopt/config.hpp"

using namespace trajopt;

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <config.json> [count] [max_time]\n", argv[0]);
    return 2;
  }
  try {
    Config c = loadConfigFile(argv[1]);
    const int count = argc > 2 ? std::atoi(argv[2]) : 500;
    if (argc > 3) {
      c.options.max_time = std::atof(argv[3]);
    }
    const Planner planner(c.model, c.options);
    const RobotModel& m = planner.model();

    // sample() returns a random collision-free pose. The fixed seed repeats the same poses.
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> unit(0, 1);
    auto sample = [&] {
      VecX q(m.numDofs());
      do {
        for (int d = 0; d < m.numDofs(); ++d) {
          const Limits& l = m.dofs[d].limits;
          q[d] = l.lower + unit(rng) * (l.upper - l.lower);
        }
      } while (!m.contacts(q).empty());
      return q;
    };

    std::map<std::string, int> outcomes;
    std::vector<double> direct, seeded;
    double duration = 0;
    long iterations = 0;
    for (int i = 0; i < count; ++i) {
      const VecX a = sample();
      const VecX b = sample();
      const PlanResult r = planner.plan({.start_position = a, .goal_position = b});

      const std::string outcome = r.ok() ? "success" : r.message;
      ++outcomes[outcome];
      iterations += r.iterations;

      // Time moves that needed an RRT search separately.
      const double milliseconds = r.solve_time * 1e3;
      if (r.seeds > 1) {
        seeded.push_back(milliseconds);
      } else {
        direct.push_back(milliseconds);
      }

      if (r.ok()) {
        duration += r.trajectory.duration();
      }
    }

    auto report = [](const char* name, std::vector<double> t) {
      if (t.empty()) {
        return;
      }

      std::sort(t.begin(), t.end());
      auto at = [&](double p) { return t[static_cast<size_t>(p * (t.size() - 1))]; };
      std::printf("%-16s n=%-5zu p50 %7.2f ms   p95 %7.2f ms   max %7.2f ms\n", name, t.size(), at(0.5),
                  at(0.95), t.back());
    };

    std::printf("%s: %d joints, %zu collision pairs\n", m.name.c_str(), m.numDofs(), m.pairs.size());
    report("direct", direct);
    report("obstructed", seeded);
    std::printf("mean trajectory %.3f s, mean iterations %.0f\n",
                duration / std::max(1, outcomes["success"]), double(iterations) / count);

    for (const auto& [k, v] : outcomes) {
      std::printf("  %4d  %s\n", v, k.c_str());
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
