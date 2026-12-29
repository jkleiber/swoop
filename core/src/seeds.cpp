#include "seeds.hpp"

#include <algorithm>
#include <cmath>

#include "clearance.hpp"

namespace trajopt {
double moveTime(const std::vector<Limits>& limits, const VecX& v0, const VecX& from, const VecX& to) {
  double t = 1e-3;
  for (int d = 0; d < static_cast<int>(limits.size()); ++d) {
    const double x = std::abs(to[d] - from[d]);
    const double v = limits[d].velocity;
    const double a = limits[d].acceleration;

    // Trapezoidal profile if the joint reaches top speed, else triangular.
    const bool reaches_top_speed = x > v * v / a;
    if (reaches_top_speed) {
      t = std::max(t, x / v + v / a);
    } else {
      t = std::max(t, 2 * std::sqrt(x / a));
    }

    // Leave time to brake from the start velocity.
    t = std::max(t, 2 * std::abs(v0[d]) / a);
  }
  return t;
}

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

MatX lineSeed(const VecX& from, const VecX& to, int segments) {
  const VecX delta = to - from;
  MatX seed(from.size(), segments + 3);
  for (int p = 0; p < segments + 3; ++p) {
    const double s = std::clamp((p - 2.0) / (segments - 2.0), 0.0, 1.0);
    seed.col(p) = from + s * s * (3 - 2 * s) * delta;
  }
  return seed;
}

MatX pathSeed(const std::vector<VecX>& path, const std::vector<Limits>& limits, const VecX& v0,
              int segments, double& travel_time) {
  // length[i]: travel time from the start to waypoint i.
  std::vector<double> length{0};
  for (size_t i = 1; i < path.size(); ++i) {
    length.push_back(length.back() + moveTime(limits, v0, path[i - 1], path[i]));
  }

  // Place the control points at equal time intervals along the path.
  size_t i = 1;
  MatX seed(v0.size(), segments + 3);
  for (int p = 0; p < segments + 3; ++p) {
    const double s = std::clamp((p - 2.0) / (segments - 2.0), 0.0, 1.0) * length.back();
    while (i + 1 < path.size() && length[i] < s) {
      ++i;
    }
    const double w = std::clamp((s - length[i - 1]) / (length[i] - length[i - 1]), 0.0, 1.0);
    seed.col(p) = path[i - 1] + w * (path[i] - path[i - 1]);
  }

  travel_time = length.back();
  return seed;
}

}  // namespace trajopt
