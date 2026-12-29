#include "swoop/internal/seeds.hpp"

#include <algorithm>
#include <cmath>

namespace swoop {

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

}  // namespace swoop
