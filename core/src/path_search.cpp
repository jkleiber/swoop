#include "swoop/internal/path_search.hpp"

#include <algorithm>
#include <cmath>

#include "swoop/internal/clearance.hpp"

namespace swoop {

std::vector<VecX> findPath(const RobotModel& model, const std::vector<Limits>& limits,
                           const std::vector<double>& floors, const VecX& start, const VecX& goal,
                           std::mt19937& rng, Clock::time_point deadline) {
  const int joint_count = model.numDofs();
  VecX speed(joint_count);
  double longest_sweep = 0;  // time for the slowest joint to cross its range at full speed
  for (int joint = 0; joint < joint_count; ++joint) {
    speed[joint] = limits[joint].velocity;
    const double sweep = (limits[joint].upper - limits[joint].lower) / speed[joint];
    longest_sweep = std::max(longest_sweep, sweep);
  }
  const double max_step = 0.15 * longest_sweep;

  // Distances between poses are the time the slowest joint needs at full speed.
  auto metric = [&](const VecX& first, const VecX& second) {
    return ((first - second).array() / speed.array()).abs().maxCoeff();
  };

  // trees[0] grows from the start, trees[1] from the goal.
  struct Tree {
    std::vector<VecX> poses;
    std::vector<int> parent;
  };
  Tree trees[2] = {{{start}, {-1}}, {{goal}, {-1}}};

  // The result of trying to grow a tree towards a target.
  enum class Growth {
    Blocked,
    Advanced,
    Reached,
  };
  auto extend = [&](Tree& tree, const VecX& target) {
    int near = 0;
    double best = kInf;
    for (int i = 0; i < static_cast<int>(tree.poses.size()); ++i) {
      const double distance = metric(tree.poses[i], target);
      if (distance < best) {
        best = distance;
        near = i;
      }
    }

    // pose is the target if it is within one step, else one step towards it.
    const bool reach = best <= max_step;
    VecX pose = target;
    if (!reach) {
      pose = tree.poses[near] + (target - tree.poses[near]) * (max_step / best);
    }

    if (!checkLine(model, floors, tree.poses[near], pose).clear) {
      return Growth::Blocked;
    }

    tree.poses.push_back(pose);
    tree.parent.push_back(near);
    return reach ? Growth::Reached : Growth::Advanced;
  };

  // Alternate the trees: extend one towards a random pose, then connect the other to it.
  std::uniform_real_distribution<double> unit(0, 1);
  std::vector<VecX> path;
  for (int iter = 0; iter < 5000 && Clock::now() < deadline && path.empty(); ++iter) {
    Tree& growing = trees[iter % 2];
    Tree& other = trees[1 - iter % 2];

    VecX sample(joint_count);
    for (int joint = 0; joint < joint_count; ++joint) {
      sample[joint] = limits[joint].lower + unit(rng) * (limits[joint].upper - limits[joint].lower);
    }
    if (extend(growing, sample) == Growth::Blocked) {
      continue;
    }

    // Extend the other tree towards the new point until it arrives or is blocked.
    const VecX target = growing.poses.back();
    Growth growth = extend(other, target);
    while (growth == Growth::Advanced) {
      growth = extend(other, target);
    }
    if (growth == Growth::Blocked) {
      continue;
    }

    // The trees met. trace() lists the poses from a node back to the root.
    auto trace = [](const Tree& tree, int node) {
      std::vector<VecX> out;
      while (node >= 0) {
        out.push_back(tree.poses[node]);
        node = tree.parent[node];
      }
      return out;
    };

    // Join start -> meeting point -> goal, without repeating the meeting point.
    path = trace(trees[0], static_cast<int>(trees[0].poses.size()) - 1);
    std::reverse(path.begin(), path.end());
    const auto tail = trace(trees[1], static_cast<int>(trees[1].poses.size()) - 1);
    path.insert(path.end(), tail.begin() + 1, tail.end());
  }

  // Shortcut between random points on the path.
  for (int k = 0; k < 40 && path.size() > 2 && Clock::now() < deadline; ++k) {
    const double segment_count = static_cast<double>(path.size() - 1);

    // Pick two random positions along the path, in order.
    double start_at = unit(rng) * segment_count;
    double end_at = unit(rng) * segment_count;
    if (start_at > end_at) {
      std::swap(start_at, end_at);
    }

    // Find the segments they are on. Skip if it is the same segment.
    const int start_segment =
        std::min(static_cast<int>(start_at), static_cast<int>(segment_count) - 1);
    const int end_segment = std::min(static_cast<int>(end_at), static_cast<int>(segment_count) - 1);
    if (start_segment == end_segment) {
      continue;
    }

    const VecX cut_start =
        path[start_segment] +
        (start_at - start_segment) * (path[start_segment + 1] - path[start_segment]);
    const VecX cut_end =
        path[end_segment] + (end_at - end_segment) * (path[end_segment + 1] - path[end_segment]);
    if (!checkLine(model, floors, cut_start, cut_end).clear) {
      continue;
    }

    // Replace the waypoints between them with the line's two ends.
    path.erase(path.begin() + start_segment + 1, path.begin() + end_segment + 1);
    path.insert(path.begin() + start_segment + 1, {cut_start, cut_end});
  }
  return path;
}

}  // namespace swoop
