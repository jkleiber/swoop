#include "swoop/internal/seeds.hpp"

#include <algorithm>
#include <cmath>

namespace swoop {

double moveTime(const std::vector<Limits>& limits, const VecX& start_velocity, const VecX& start,
                const VecX& end) {
  double time = 1e-3;
  for (int joint = 0; joint < static_cast<int>(limits.size()); ++joint) {
    const double distance = std::abs(end[joint] - start[joint]);
    const double top_speed = limits[joint].velocity;
    const double acceleration = limits[joint].acceleration;

    // Trapezoidal profile if the joint reaches top speed, else triangular.
    const bool reaches_top_speed = distance > top_speed * top_speed / acceleration;
    if (reaches_top_speed) {
      time = std::max(time, distance / top_speed + top_speed / acceleration);
    } else {
      time = std::max(time, 2 * std::sqrt(distance / acceleration));
    }

    // Leave time to brake from the start velocity.
    time = std::max(time, 2 * std::abs(start_velocity[joint]) / acceleration);
  }
  return time;
}

MatX lineSeed(const VecX& start, const VecX& end, int segments) {
  const VecX delta = end - start;
  MatX seed(start.size(), segments + 3);
  for (int point = 0; point < segments + 3; ++point) {
    const double fraction = std::clamp((point - 2.0) / (segments - 2.0), 0.0, 1.0);
    seed.col(point) = start + fraction * fraction * (3 - 2 * fraction) * delta;
  }
  return seed;
}

MatX pathSeed(const std::vector<VecX>& path, const std::vector<Limits>& limits,
              const VecX& start_velocity, int segments, double& travel_time) {
  std::vector<double> arrival_times{0};  // at each waypoint, since the start
  for (size_t i = 1; i < path.size(); ++i) {
    const double leg_time = moveTime(limits, start_velocity, path[i - 1], path[i]);
    arrival_times.push_back(arrival_times.back() + leg_time);
  }

  // Place the control points at equal time intervals along the path.
  size_t leg = 1;
  MatX seed(start_velocity.size(), segments + 3);
  for (int point = 0; point < segments + 3; ++point) {
    const double progress = std::clamp((point - 2.0) / (segments - 2.0), 0.0, 1.0);
    const double time = progress * arrival_times.back();
    while (leg + 1 < path.size() && arrival_times[leg] < time) {
      ++leg;
    }

    const double leg_start = arrival_times[leg - 1];
    const double leg_time = arrival_times[leg] - leg_start;
    const double fraction = std::clamp((time - leg_start) / leg_time, 0.0, 1.0);
    seed.col(point) = path[leg - 1] + fraction * (path[leg] - path[leg - 1]);
  }

  travel_time = arrival_times.back();
  return seed;
}

}  // namespace swoop
