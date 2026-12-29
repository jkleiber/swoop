#include <gtest/gtest.h>

#include <random>

#include "swoop/model.hpp"

using namespace swoop;

namespace {

struct Random {
  std::mt19937 rng{7};
  double uniform(double low, double high) {
    return std::uniform_real_distribution<double>(low, high)(rng);
  }
  Vec3 vec(double extent) {
    return {uniform(-extent, extent), uniform(-extent, extent), uniform(-extent, extent)};
  }
  Pose pose(double extent) { return {rpyToMatrix(vec(3.1)), vec(extent)}; }
  Shape shape() {
    Shape shape;
    shape.pose = pose(0.2);
    shape.radius = uniform(0, 0.1);
    const int dims = static_cast<int>(uniform(0, 4));  // point, segment, plate or box
    for (int i = 0; i < dims; ++i) {
      shape.half[i] = uniform(0.05, 0.5);
    }
    return shape;
  }
};

// Reference distance between box cores by alternating projection.
double referenceDistance(const Shape& shape_a, const Pose& pose_a, const Shape& shape_b,
                         const Pose& pose_b) {
  auto project = [](const Shape& shape, const Pose& pose, const Vec3& point) {
    const Pose world = pose * shape.pose;
    const Vec3 local = world.rotation.transpose() * (point - world.translation);
    return Vec3(world * Vec3(local.cwiseMax(-shape.half).cwiseMin(shape.half)));
  };

  // Alternate projections until on_b moves by less than 1e-13.
  Vec3 on_b = pose_b * shape_b.pose.translation;
  Vec3 on_a = on_b;
  for (int i = 0; i < 20000; ++i) {
    on_a = project(shape_a, pose_a, on_b);
    const Vec3 next = project(shape_b, pose_b, on_a);
    if ((next - on_b).norm() < 1e-13) {
      break;
    }
    on_b = next;
  }
  return (on_a - on_b).norm();
}

}  // namespace

TEST(Distance, KnownValues) {
  const auto shape_a = Shape::sphere("a", {0, 0, 0}, 0.1);
  const auto shape_b = Shape::sphere("b", {1, 0, 0}, 0.2);
  EXPECT_NEAR(shapeDistance(shape_a, {}, shape_b, {}).value, 0.7, 1e-12);

  const auto box = Shape::box("box", {1, 1, 1});
  EXPECT_NEAR(shapeDistance(box, {}, shape_b, {}).value, 0.3, 1e-9);
  EXPECT_NEAR(shapeDistance(box, {}, Shape::sphere("c", {0.4, 0, 0}, 0.1), {}).value, -0.2, 1e-9);

  const auto along_x = Shape::capsule("x", {-1, 0, 0}, {1, 0, 0}, 0.1);
  const auto along_y = Shape::capsule("y", {0, -1, 0.5}, {0, 1, 0.5}, 0.1);
  EXPECT_NEAR(shapeDistance(along_x, {}, along_y, {}).value, 0.3, 1e-12);

  // Crossing capsule axes: fully overlapping radii.
  const auto along_z = Shape::capsule("z", {0, 0, -1}, {0, 0, 1}, 0.1);
  EXPECT_NEAR(shapeDistance(along_x, {}, along_z, {}).value, -0.2, 1e-9);
}

TEST(Distance, MatchesReferenceWhenSeparated) {
  Random random;
  int separated = 0;
  for (int i = 0; i < 5000; ++i) {
    const Shape shape_a = random.shape(), shape_b = random.shape();
    const Pose pose_a = random.pose(0.6), pose_b = random.pose(0.6);
    const double ref = referenceDistance(shape_a, pose_a, shape_b, pose_b);
    if (ref < 1e-3) {
      continue;
    }
    ++separated;

    // The distance must match the reference and the gap between the closest points.
    const Distance distance = shapeDistance(shape_a, pose_a, shape_b, pose_b);
    ASSERT_NEAR(distance.value, ref - shape_a.radius - shape_b.radius, 2e-5) << "case " << i;
    ASSERT_NEAR((distance.point_a - distance.point_b).dot(distance.normal), distance.value, 1e-7);
  }
  EXPECT_GT(separated, 1500);
}

TEST(Distance, PenetrationIsResolvedByMovingAlongNormal) {
  Random random;
  int penetrating = 0;
  for (int i = 0; i < 5000; ++i) {
    const Shape shape_a = random.shape(), shape_b = random.shape();
    const Pose pose_a = random.pose(0.2), pose_b = random.pose(0.2);
    const Distance distance = shapeDistance(shape_a, pose_a, shape_b, pose_b);
    if (distance.value >= -1e-6) {
      continue;
    }
    ++penetrating;

    // Moving a by the depth plus 1 mm along the normal must leave a 1 mm gap.
    Pose moved = pose_a;
    moved.translation += (-distance.value + 1e-3) * distance.normal;
    ASSERT_NEAR(shapeDistance(shape_a, moved, shape_b, pose_b).value, 1e-3, 1e-5) << "case " << i;

    // No random direction gets out with a shorter move.
    Vec3 dir = random.vec(1).normalized();
    moved.translation = pose_a.translation + (-distance.value - 1e-4) * dir;
    ASSERT_LT(shapeDistance(shape_a, moved, shape_b, pose_b).value, 1e-6) << "case " << i;
  }
  EXPECT_GT(penetrating, 1000);
}

TEST(Distance, CutoffReturnsLowerBound) {
  Random random;
  for (int i = 0; i < 3000; ++i) {
    // With a cutoff the result must never exceed the exact distance.
    const Shape shape_a = random.shape(), shape_b = random.shape();
    const Pose pose_a = random.pose(1), pose_b = random.pose(1);
    const double exact = shapeDistance(shape_a, pose_a, shape_b, pose_b).value;
    const double quick = shapeDistance(shape_a, pose_a, shape_b, pose_b, 0.05).value;
    EXPECT_LE(quick, exact + 1e-7);
    if (exact <= 0.05) {
      EXPECT_NEAR(quick, exact, 1e-9);
    } else {
      EXPECT_GT(quick, 0.05);
    }
  }
}
