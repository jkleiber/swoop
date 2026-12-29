#include "swoop/internal/path_search.hpp"

#include <algorithm>
#include <cmath>

#include "swoop/internal/clearance.hpp"

namespace swoop {

std::vector<VecX> findPath(const RobotModel& model, const std::vector<Limits>& limits,
                           const std::vector<double>& floors, const VecX& start, const VecX& goal,
                           std::mt19937& rng, Clock::time_point deadline) {
  // metric(): travel time of the slowest joint at full speed. Steps cover 15% of the longest range.
  const int n = model.numDofs();
  VecX speed(n);
  double extent = 0;
  for (int d = 0; d < n; ++d) {
    speed[d] = limits[d].velocity;
    extent = std::max(extent, (limits[d].upper - limits[d].lower) / speed[d]);
  }
  const double max_step = 0.15 * extent;
  auto metric = [&](const VecX& a, const VecX& b) {
    return ((a - b).array() / speed.array()).abs().maxCoeff();
  };

  // trees[0] grows from the start, trees[1] from the goal.
  struct Tree {
    std::vector<VecX> q;
    std::vector<int> parent;
  };
  Tree trees[2] = {{{start}, {-1}}, {{goal}, {-1}}};

  // The result of trying to grow a tree towards a target.
  enum class Growth {
    Blocked,
    Advanced,
    Reached,
  };
  auto extend = [&](Tree& t, const VecX& target) {
    int near = 0;
    double best = kInf;
    for (int i = 0; i < static_cast<int>(t.q.size()); ++i) {
      const double m = metric(t.q[i], target);
      if (m < best) {
        best = m;
        near = i;
      }
    }

    // q is the target if it is within one step, else one step towards it.
    const bool reach = best <= max_step;
    VecX q = target;
    if (!reach) {
      q = t.q[near] + (target - t.q[near]) * (max_step / best);
    }

    if (!checkLine(model, floors, t.q[near], q).clear) {
      return Growth::Blocked;
    }

    t.q.push_back(q);
    t.parent.push_back(near);
    return reach ? Growth::Reached : Growth::Advanced;
  };

  // Alternate the trees: extend one towards a random pose, then connect the other to it.
  std::uniform_real_distribution<double> unit(0, 1);
  std::vector<VecX> path;
  for (int iter = 0; iter < 5000 && Clock::now() < deadline && path.empty(); ++iter) {
    Tree& a = trees[iter % 2];
    Tree& b = trees[1 - iter % 2];

    VecX sample(n);
    for (int d = 0; d < n; ++d) {
      sample[d] = limits[d].lower + unit(rng) * (limits[d].upper - limits[d].lower);
    }
    if (extend(a, sample) == Growth::Blocked) {
      continue;
    }

    // Extend tree b towards a's new point until it arrives or is blocked.
    const VecX target = a.q.back();
    Growth growth = extend(b, target);
    while (growth == Growth::Advanced) {
      growth = extend(b, target);
    }
    if (growth == Growth::Blocked) {
      continue;
    }

    // The trees met. trace() lists the points from node i back to the root.
    auto trace = [](const Tree& t, int i) {
      std::vector<VecX> out;
      while (i >= 0) {
        out.push_back(t.q[i]);
        i = t.parent[i];
      }
      return out;
    };

    // Join start -> meeting point -> goal, without repeating the meeting point.
    path = trace(trees[0], static_cast<int>(trees[0].q.size()) - 1);
    std::reverse(path.begin(), path.end());
    const auto tail = trace(trees[1], static_cast<int>(trees[1].q.size()) - 1);
    path.insert(path.end(), tail.begin() + 1, tail.end());
  }

  // Shortcut between random points on the path.
  for (int k = 0; k < 40 && path.size() > 2 && Clock::now() < deadline; ++k) {
    const double m = static_cast<double>(path.size() - 1);

    // Pick two random positions along the path, s0 < s1.
    double s0 = unit(rng) * m;
    double s1 = unit(rng) * m;
    if (s0 > s1) {
      std::swap(s0, s1);
    }

    // Find the segments they are on. Skip if it is the same segment.
    const int i0 = std::min(static_cast<int>(s0), static_cast<int>(m) - 1);
    const int i1 = std::min(static_cast<int>(s1), static_cast<int>(m) - 1);
    if (i0 == i1) {
      continue;
    }

    const VecX a = path[i0] + (s0 - i0) * (path[i0 + 1] - path[i0]);
    const VecX b = path[i1] + (s1 - i1) * (path[i1 + 1] - path[i1]);
    if (!checkLine(model, floors, a, b).clear) {
      continue;
    }

    // Replace the waypoints between them with the line's two ends.
    path.erase(path.begin() + i0 + 1, path.begin() + i1 + 1);
    path.insert(path.begin() + i0 + 1, {a, b});
  }
  return path;
}

}  // namespace swoop
