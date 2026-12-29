// Signed distance between rounded boxes.
//
// The box cores are measured exactly: closed form for segments, GJK when
// separated, and the separating-axis test for penetration depth (the Minkowski
// difference of two boxes is a zonotope whose facet normals are the SAT axes).
// The rounding radii are then subtracted.
#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "swoop/model.hpp"

namespace swoop {
namespace {

struct Box {
  Vec3 center;
  Mat3 rotation;
  Vec3 half;

  // Furthest point along the direction; centred on edges/faces perpendicular to it.
  Vec3 support(const Vec3& direction) const {
    Vec3 local = rotation.transpose() * direction;
    const double eps = 1e-9 * direction.norm();
    for (int i = 0; i < 3; ++i) {
      if (local[i] > eps) {
        local[i] = half[i];
      } else if (local[i] < -eps) {
        local[i] = -half[i];
      } else {
        local[i] = 0.0;
      }
    }
    return center + rotation * local;
  }
  double extent(const Vec3& direction) const {
    return (rotation.transpose() * direction).cwiseAbs().dot(half);
  }
  int dims() const { return (half.array() > 0).count(); }
};

void closestSegments(const Vec3& start1, const Vec3& end1, const Vec3& start2, const Vec3& end2,
                     Vec3& closest1, Vec3& closest2) {
  const Vec3 direction1 = end1 - start1;
  const Vec3 direction2 = end2 - start2;
  const Vec3 offset = start1 - start2;
  const double length1_sq = direction1.squaredNorm();
  const double length2_sq = direction2.squaredNorm();
  const double projection2 = direction2.dot(offset);

  // Solve for how far along each segment its closest point is, from 0 (start) to 1 (end).
  // A segment shorter than 1e-7 m counts as a point.
  constexpr double kEps = 1e-14;
  double fraction1 = 0;
  double fraction2 = 0;
  if (length1_sq <= kEps) {
    if (length2_sq > kEps) {
      fraction2 = std::clamp(projection2 / length2_sq, 0.0, 1.0);
    }
  } else {
    const double projection1 = direction1.dot(offset);
    if (length2_sq <= kEps) {
      fraction1 = std::clamp(-projection1 / length1_sq, 0.0, 1.0);
    } else {
      // Closest points of the two infinite lines.
      const double alignment = direction1.dot(direction2);
      const double determinant = length1_sq * length2_sq - alignment * alignment;
      const bool parallel = determinant <= 1e-12 * length1_sq * length2_sq;
      if (parallel) {
        fraction1 = 0.5;
      } else {
        fraction1 = std::clamp((alignment * projection2 - projection1 * length2_sq) / determinant,
                               0.0, 1.0);
      }

      // Clamp fraction2 to [0, 1] and recompute fraction1.
      fraction2 = (alignment * fraction1 + projection2) / length2_sq;
      if (fraction2 < 0) {
        fraction2 = 0;
        fraction1 = std::clamp(-projection1 / length1_sq, 0.0, 1.0);
      } else if (fraction2 > 1) {
        fraction2 = 1;
        fraction1 = std::clamp((alignment - projection1) / length1_sq, 0.0, 1.0);
      }
    }
  }

  closest1 = start1 + fraction1 * direction1;
  closest2 = start2 + fraction2 * direction2;
}

struct Vertex {
  Vec3 difference, point_a, point_b;  // difference = point_a - point_b
};

using Weights = std::array<double, 4>;

// Weights of the vertices that give the point closest to the origin, on the plane or line through
// them. Returns false if that point is outside the vertices, or if they are degenerate.
bool closestWeights(const std::array<const Vertex*, 4>& vertices, int size, Weights& weights) {
  weights.fill(0);
  if (size == 1) {
    weights[0] = 1;
    return true;
  }

  // Minimize the distance from the origin to base plus a weighted sum of the edges,
  // by solving the normal equations. gram holds the dot products of the edges.
  const Vec3& base = vertices[0]->difference;
  const Vec3 edge1 = vertices[1]->difference - base;
  const double gram11 = edge1.squaredNorm();
  if (size == 2) {
    if (gram11 <= 1e-24) {
      return false;
    }
    weights[1] = -edge1.dot(base) / gram11;
  } else if (size == 3) {
    const Vec3 edge2 = vertices[2]->difference - base;
    const double gram22 = edge2.squaredNorm();
    const double gram12 = edge1.dot(edge2);
    const double determinant = gram11 * gram22 - gram12 * gram12;
    if (determinant <= 1e-12 * gram11 * gram22) {
      return false;
    }
    const double target1 = -edge1.dot(base);
    const double target2 = -edge2.dot(base);
    weights[1] = (gram22 * target1 - gram12 * target2) / determinant;
    weights[2] = (gram11 * target2 - gram12 * target1) / determinant;
  } else {
    const Vec3 edge2 = vertices[2]->difference - base;
    const Vec3 edge3 = vertices[3]->difference - base;
    const Vec3 normal23 = edge2.cross(edge3);
    const double determinant = edge1.dot(normal23);
    const double lengths_sq = gram11 * edge2.squaredNorm() * edge3.squaredNorm();
    if (determinant * determinant <= 1e-12 * lengths_sq) {
      return false;
    }
    weights[1] = -base.dot(normal23) / determinant;
    weights[2] = -base.dot(edge3.cross(edge1)) / determinant;
    weights[3] = -base.dot(edge1.cross(edge2)) / determinant;
  }

  weights[0] = 1 - weights[1] - weights[2] - weights[3];
  return *std::min_element(weights.begin(), weights.begin() + size) >= 0;
}

// Returns the point of the simplex closest to the origin, and keeps only the vertices that
// support it. Tries every sub-simplex, which is at most 15 tiny solves and avoids the usual
// region bookkeeping.
Vec3 reduceSimplex(std::array<Vertex, 4>& simplex, int& count, Weights& weights) {
  double best = kInf;
  Vec3 best_point = Vec3::Zero();
  int best_mask = 1;
  Weights best_weights{};
  for (int mask = 1; mask < (1 << count); ++mask) {
    std::array<const Vertex*, 4> vertices{};
    int size = 0;
    for (int i = 0; i < count; ++i) {
      const bool included = (mask >> i) & 1;
      if (included) {
        vertices[size] = &simplex[i];
        ++size;
      }
    }

    // Skipping is safe: a smaller sub-simplex holds the closest point.
    Weights trial_weights;
    if (!closestWeights(vertices, size, trial_weights)) {
      continue;
    }

    Vec3 point = Vec3::Zero();
    for (int i = 0; i < size; ++i) {
      point += trial_weights[i] * vertices[i]->difference;
    }
    const double distance_sq = point.squaredNorm();
    if (distance_sq < best) {
      best = distance_sq;
      best_point = point;
      best_mask = mask;
      best_weights = trial_weights;
    }
  }

  // Keep only the vertices of the best sub-simplex.
  int kept = 0;
  for (int i = 0; i < count; ++i) {
    const bool included = (best_mask >> i) & 1;
    if (included) {
      simplex[kept] = simplex[i];
      ++kept;
    }
  }
  count = kept;
  weights = best_weights;
  return best_point;
}

// Returns the core distance, 0 if intersecting.
double gjk(const Box& box_a, const Box& box_b, Vec3& closest_a, Vec3& closest_b) {
  // Start from the difference of the two centres.
  std::array<Vertex, 4> simplex;
  Weights weights{1, 0, 0, 0};
  int count = 1;
  simplex[0] = {box_a.center - box_b.center, box_a.center, box_b.center};
  Vec3 closest = simplex[0].difference;
  const double scale_sq =
      std::max(closest.squaredNorm(), box_a.half.squaredNorm() + box_b.half.squaredNorm());
  for (int iter = 0; iter < 40; ++iter) {
    // Reaching the origin means the boxes intersect.
    const double distance_sq = closest.squaredNorm();
    if (distance_sq <= 1e-18 * std::max(1.0, scale_sq)) {
      return 0;
    }

    // Take the support point towards the origin. Stop if it is no closer.
    const Vec3 support_a = box_a.support(-closest);
    const Vec3 support_b = box_b.support(closest);
    const Vec3 support = support_a - support_b;
    if (distance_sq - closest.dot(support) <= 1e-10 * distance_sq) {
      break;
    }

    // A repeated vertex means the search has converged.
    bool repeat = false;
    for (int i = 0; i < count; ++i) {
      repeat |= (simplex[i].difference - support).squaredNorm() < 1e-24;
    }
    if (repeat || count == 4) {
      break;
    }

    // Add the vertex and reduce the simplex. Restore the old one if the distance did not shrink.
    const auto old_simplex = simplex;
    const auto old_weights = weights;
    const int old_count = count;
    simplex[count] = {support, support_a, support_b};
    ++count;
    const Vec3 next = reduceSimplex(simplex, count, weights);
    if (next.squaredNorm() >= distance_sq) {  // no progress at machine precision
      simplex = old_simplex;
      weights = old_weights;
      count = old_count;
      break;
    }
    closest = next;
  }

  // Closest point on each box: the weighted sum of its support points.
  closest_a.setZero();
  closest_b.setZero();
  for (int i = 0; i < count; ++i) {
    closest_a += weights[i] * simplex[i].point_a;
    closest_b += weights[i] * simplex[i].point_b;
  }
  return closest.norm();
}

}  // namespace

Shape Shape::sphere(std::string name, const Vec3& center, double radius) {
  Shape shape;
  shape.name = std::move(name);
  shape.pose.translation = center;
  shape.radius = radius;
  return shape;
}

Shape Shape::capsule(std::string name, const Vec3& start, const Vec3& end, double radius) {
  // A capsule is a box with length only along z, padded by the radius.
  Shape shape = sphere(std::move(name), 0.5 * (start + end), radius);

  const Vec3 axis = end - start;
  shape.half.z() = 0.5 * axis.norm();
  if (shape.half.z() > 0) {
    shape.pose.rotation =
        Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), axis).toRotationMatrix();
  }
  return shape;
}

Shape Shape::box(std::string name, const Vec3& size, const Pose& pose) {
  Shape shape;
  shape.name = std::move(name);
  shape.half = 0.5 * size;
  shape.pose = pose;
  return shape;
}

Distance shapeDistance(const Shape& shape_a, const Pose& pose_a, const Shape& shape_b,
                       const Pose& pose_b, double cutoff) {
  const Box box_a{pose_a * shape_a.pose.translation, pose_a.rotation * shape_a.pose.rotation,
                  shape_a.half};
  const Box box_b{pose_b * shape_b.pose.translation, pose_b.rotation * shape_b.pose.rotation,
                  shape_b.half};
  const double radii = shape_a.radius + shape_b.radius;
  const Vec3 delta = box_a.center - box_b.center;
  Distance out;

  // Return early if the bounding spheres are further apart than the cutoff.
  const double sphere_bound = delta.norm() - box_a.half.norm() - box_b.half.norm() - radii;
  if (sphere_bound > cutoff) {
    out.value = sphere_bound;
    return out;
  }

  // Separating axes: 0-2 faces of box A, 3-5 faces of box B, 6-14 edge pairs.
  double sat = -kInf;
  Vec3 sat_normal = Vec3::UnitZ();
  int sat_axis = 0;
  for (int k = 0; k < 15; ++k) {
    // Candidate axis. Skip the cross product of parallel edges.
    Vec3 axis;
    if (k < 3) {
      axis = box_a.rotation.col(k);
    } else if (k < 6) {
      axis = box_b.rotation.col(k - 3);
    } else {
      axis = box_a.rotation.col((k - 6) / 3).cross(box_b.rotation.col((k - 6) % 3));
      const double length = axis.norm();
      if (length < 1e-6) {
        continue;
      }
      axis /= length;
    }

    // Flip the axis to point from box B to box A.
    double projection = axis.dot(delta);
    if (projection < 0) {
      projection = -projection;
      axis = -axis;
    }

    // Separation along this axis. Keep the axis with the largest.
    const double separation = projection - box_a.extent(axis) - box_b.extent(axis);

    // Prefer face axes on ties so that contact points are well conditioned.
    const bool face_axis = k < 6;
    const double tie_break = face_axis ? 0 : 1e-9;
    if (separation > sat + tie_break) {
      sat = separation;
      sat_normal = axis;
      sat_axis = k;
    }
  }

  // The separation is a lower bound on distance: return early if it exceeds the cutoff.
  if (sat - radii > cutoff) {
    out.value = sat - radii;
    return out;
  }

  // Exact distance between the cores. It stays 0 when solid boxes overlap.
  Vec3 point_a, point_b;
  double core = 0;
  const int dims_a = box_a.dims();
  const int dims_b = box_b.dims();
  if (dims_a <= 1 && dims_b <= 1) {
    const Vec3 half_edge_a = box_a.rotation * box_a.half;
    const Vec3 half_edge_b = box_b.rotation * box_b.half;
    closestSegments(box_a.center - half_edge_a, box_a.center + half_edge_a,
                    box_b.center - half_edge_b, box_b.center + half_edge_b, point_a, point_b);
    core = (point_a - point_b).norm();
  } else if (sat > 0 || dims_a + dims_b < 4) {
    core = gjk(box_a, box_b, point_a, point_b);
  }

  // Separated: the normal runs between the closest points.
  if (core > 1e-8) {
    out.normal = (point_a - point_b) / core;
    out.value = core - radii;
  } else {
    // Touching or penetrating cores. Place the points so that a line between them is
    // parallel to the normal, which makes the distance gradient exact.
    const double depth = std::min(sat, 0.0);
    out.normal = sat_normal;
    if (sat_axis < 3) {
      point_b = box_b.support(sat_normal);
      point_a = point_b + depth * sat_normal;
    } else if (sat_axis < 6) {
      point_a = box_a.support(-sat_normal);
      point_b = point_a - depth * sat_normal;
    } else {
      const int edge_a = (sat_axis - 6) / 3;
      const int edge_b = (sat_axis - 6) % 3;
      const Vec3 half_edge_a = box_a.rotation.col(edge_a) * box_a.half[edge_a];
      const Vec3 half_edge_b = box_b.rotation.col(edge_b) * box_b.half[edge_b];
      const Vec3 edge_center_a = box_a.support(-sat_normal);
      const Vec3 edge_center_b = box_b.support(sat_normal);
      closestSegments(edge_center_a - half_edge_a, edge_center_a + half_edge_a,
                      edge_center_b - half_edge_b, edge_center_b + half_edge_b, point_a, point_b);
    }
    out.value = depth - radii;
  }

  // Move both points from the cores out to the rounded surfaces.
  out.point_a = point_a - shape_a.radius * out.normal;
  out.point_b = point_b + shape_b.radius * out.normal;
  return out;
}

}  // namespace swoop
