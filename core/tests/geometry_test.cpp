#include <gtest/gtest.h>

#include <random>

#include "trajopt/model.hpp"

using namespace trajopt;

namespace {

struct Random {
  std::mt19937 rng{7};
  double uniform(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
  Vec3 vec(double r) { return {uniform(-r, r), uniform(-r, r), uniform(-r, r)}; }
  Pose pose(double r) { return {rpyToMatrix(vec(3.1)), vec(r)}; }
  Shape shape() {
    Shape s;
    s.pose = pose(0.2);
    s.radius = uniform(0, 0.1);
    const int dims = static_cast<int>(uniform(0, 4));  // point, segment, plate or box
    for (int i = 0; i < dims; ++i) {
      s.half[i] = uniform(0.05, 0.5);
    }
    return s;
  }
};

// Reference distance between box cores by alternating projection.
double referenceDistance(const Shape& a, const Pose& pa, const Shape& b, const Pose& pb) {
  auto project = [](const Shape& s, const Pose& p, const Vec3& x) {
    const Pose T = p * s.pose;
    const Vec3 l = T.R.transpose() * (x - T.p);
    return Vec3(T * Vec3(l.cwiseMax(-s.half).cwiseMin(s.half)));
  };

  // Alternate projections until y moves by less than 1e-13.
  Vec3 y = pb * b.pose.p;
  Vec3 x = y;
  for (int i = 0; i < 20000; ++i) {
    x = project(a, pa, y);
    const Vec3 next = project(b, pb, x);
    if ((next - y).norm() < 1e-13) {
      break;
    }
    y = next;
  }
  return (x - y).norm();
}

}  // namespace

TEST(Distance, KnownValues) {
  const auto a = Shape::sphere("a", {0, 0, 0}, 0.1);
  const auto b = Shape::sphere("b", {1, 0, 0}, 0.2);
  EXPECT_NEAR(shapeDistance(a, {}, b, {}).value, 0.7, 1e-12);

  const auto box = Shape::box("box", {1, 1, 1});
  EXPECT_NEAR(shapeDistance(box, {}, b, {}).value, 0.3, 1e-9);
  EXPECT_NEAR(shapeDistance(box, {}, Shape::sphere("c", {0.4, 0, 0}, 0.1), {}).value, -0.2, 1e-9);

  const auto cx = Shape::capsule("x", {-1, 0, 0}, {1, 0, 0}, 0.1);
  const auto cy = Shape::capsule("y", {0, -1, 0.5}, {0, 1, 0.5}, 0.1);
  EXPECT_NEAR(shapeDistance(cx, {}, cy, {}).value, 0.3, 1e-12);

  // Crossing capsule axes: fully overlapping radii.
  const auto cz = Shape::capsule("z", {0, 0, -1}, {0, 0, 1}, 0.1);
  EXPECT_NEAR(shapeDistance(cx, {}, cz, {}).value, -0.2, 1e-9);
}

TEST(Distance, MatchesReferenceWhenSeparated) {
  Random r;
  int separated = 0;
  for (int i = 0; i < 5000; ++i) {
    const Shape a = r.shape(), b = r.shape();
    const Pose pa = r.pose(0.6), pb = r.pose(0.6);
    const double ref = referenceDistance(a, pa, b, pb);
    if (ref < 1e-3) {
      continue;
    }
    ++separated;

    // The distance must match the reference and the gap between the closest points.
    const Distance d = shapeDistance(a, pa, b, pb);
    ASSERT_NEAR(d.value, ref - a.radius - b.radius, 2e-5) << "case " << i;
    ASSERT_NEAR((d.point_a - d.point_b).dot(d.normal), d.value, 1e-7);
  }
  EXPECT_GT(separated, 1500);
}

TEST(Distance, PenetrationIsResolvedByMovingAlongNormal) {
  Random r;
  int penetrating = 0;
  for (int i = 0; i < 5000; ++i) {
    const Shape a = r.shape(), b = r.shape();
    const Pose pa = r.pose(0.2), pb = r.pose(0.2);
    const Distance d = shapeDistance(a, pa, b, pb);
    if (d.value >= -1e-6) {
      continue;
    }
    ++penetrating;

    // Moving a by the depth plus 1 mm along the normal must leave a 1 mm gap.
    Pose moved = pa;
    moved.p += (-d.value + 1e-3) * d.normal;
    ASSERT_NEAR(shapeDistance(a, moved, b, pb).value, 1e-3, 1e-5) << "case " << i;

    // No random direction gets out with a shorter move.
    Vec3 dir = r.vec(1).normalized();
    moved.p = pa.p + (-d.value - 1e-4) * dir;
    ASSERT_LT(shapeDistance(a, moved, b, pb).value, 1e-6) << "case " << i;
  }
  EXPECT_GT(penetrating, 1000);
}

TEST(Distance, CutoffReturnsLowerBound) {
  Random r;
  for (int i = 0; i < 3000; ++i) {
    // With a cutoff the result must never exceed the exact distance.
    const Shape a = r.shape(), b = r.shape();
    const Pose pa = r.pose(1), pb = r.pose(1);
    const double exact = shapeDistance(a, pa, b, pb).value;
    const double quick = shapeDistance(a, pa, b, pb, 0.05).value;
    EXPECT_LE(quick, exact + 1e-7);
    if (exact <= 0.05) {
      EXPECT_NEAR(quick, exact, 1e-9);
    } else {
      EXPECT_GT(quick, 0.05);
    }
  }
}
