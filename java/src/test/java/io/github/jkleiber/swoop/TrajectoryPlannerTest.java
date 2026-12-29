package io.github.jkleiber.swoop;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import io.github.jkleiber.swoop.ArmConfig.Motor;
import io.github.jkleiber.swoop.ArmConfig.Shape;
import io.github.jkleiber.swoop.ArmConfig.Stage;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.TimeUnit;
import java.util.function.Function;
import org.junit.jupiter.api.Test;

class TrajectoryPlannerTest {
  private static ArmConfig.Builder twoStage() {
    return ArmConfig.builder("test \"arm\" é")
        .collisionMargin(0.02)
        .plannerOption("max_time", 5)
        .obstacle(Shape.box("floor", 4, 4, 0.1).at(0, 0, -0.05, 0, 0, 0))
        .stage(
            Stage.linear("lift", 0, 0, 1)
                .origin(0, 0, 0.3)
                .limits(0, 1, 1.5, 6)
                .mass(4, 0, 0, 0)
                .motor(
                    Motor.preset("neo")
                        .count(2)
                        .gearRatio(8)
                        .drumRadius(0.025)
                        .currentLimits(60, 40)))
        .stage(
            Stage.rotational("arm", 0, 1, 0)
                .limits(-3, 3, 6, 30)
                .mass(2, 0.3, 0, 0)
                .motor(Motor.custom(2.6, 105, 1.8, 594.4, 12).gearRatio(50).currentLimits(60, 40))
                .shape(Shape.capsule("tube", 0, 0, 0, 0.6, 0, 0, 0.03)));
  }

  @Test
  void plansWithConfigBuiltInCode() {
    try (TrajectoryPlanner planner = new TrajectoryPlanner(twoStage().build())) {
      assertEquals(List.of("lift", "arm"), planner.jointNames());
      assertEquals(List.of("world/floor and arm/tube"), planner.collisionPairs());

      PlanResult result = planner.plan(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.8, 2.0));
      assertTrue(result.isSuccess(), result.message());
      Trajectory trajectory = result.trajectory().orElseThrow();
      double duration = trajectory.duration();
      assertArrayEquals(new double[] {0, 0}, trajectory.sample(0).position(), 1e-9);
      assertArrayEquals(new double[] {0.8, 2.0}, trajectory.sample(duration).position(), 1e-9);

      // Velocity and acceleration are the true derivatives of position.
      double step = 1e-5;
      for (double time = 0.05; time < duration - 0.05; time += 0.013) {
        JointState before = trajectory.sample(time - step);
        JointState now = trajectory.sample(time);
        JointState after = trajectory.sample(time + step);
        for (int j = 0; j < 2; j++) {
          double velocity = (after.position()[j] - before.position()[j]) / (2 * step);
          double acceleration = (after.velocity()[j] - before.velocity()[j]) / (2 * step);
          assertEquals(velocity, now.velocity()[j], 1e-4);
          assertEquals(acceleration, now.acceleration()[j], 1e-2);
        }
      }
    }
  }

  @Test
  void replansWhileMoving() {
    try (TrajectoryPlanner planner = new TrajectoryPlanner(twoStage().build())) {
      // Plan a move, then replan to a new goal from its state at 0.2 s.
      Trajectory first =
          planner
              .plan(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.8, 2.0))
              .trajectory()
              .orElseThrow();
      JointState now = first.sample(0.2);
      PlanResult next = planner.plan(PlanRequest.of(now, 0.5, -0.5));
      assertTrue(next.isSuccess(), next.message());

      JointState start = next.trajectory().orElseThrow().sample(0);
      assertArrayEquals(now.position(), start.position(), 1e-9);
      assertArrayEquals(now.velocity(), start.velocity(), 1e-9);
      assertArrayEquals(now.acceleration(), start.acceleration(), 1e-9);

      // From encoders: velocity is known, acceleration is not.
      PlanResult measured =
          planner.plan(PlanRequest.of(JointState.moving(now.position(), now.velocity()), 0.5, -0.5));
      assertTrue(measured.isSuccess(), measured.message());
      assertArrayEquals(
          now.velocity(), measured.trajectory().orElseThrow().sample(0).velocity(), 1e-9);
    }
  }

  @Test
  void changingConstraintsChangesThePlan() {
    // The same arm, with and without a slow wrist added.
    ArmConfig fast = twoStage().build();
    ArmConfig weak =
        twoStage()
            .stage(Stage.rotational("wrist", 0, 1, 0).origin(0.6, 0, 0).limits(-1, 1, 0.5, 2))
            .build();

    // The arm with the slow wrist must take longer.
    try (TrajectoryPlanner fastPlanner = new TrajectoryPlanner(fast);
        TrajectoryPlanner weakPlanner = new TrajectoryPlanner(weak)) {
      double quick =
          fastPlanner
              .plan(PlanRequest.of(JointState.atRest(0.2, 0.0), 0.5, 1.0))
              .trajectory()
              .orElseThrow()
              .duration();
      double slow =
          weakPlanner
              .plan(PlanRequest.of(JointState.atRest(0.2, 0.0, 0.0), 0.5, 1.0, 1.0))
              .trajectory()
              .orElseThrow()
              .duration();
      assertTrue(slow > 2.0 && slow > quick, slow + " vs " + quick);
    }
  }

  @Test
  void loadsTheSharedExampleFile() throws Exception {
    ArmConfig config = ArmConfig.fromFile(Path.of(System.getProperty("robots"), "elevator_arm.json"));
    try (TrajectoryPlanner planner = new TrajectoryPlanner(config)) {
      assertEquals(List.of("elevator", "shoulder", "wrist"), planner.jointNames());
      assertTrue(planner.contacts(0.3, 1.0, 0).isEmpty());
      List<TrajectoryPlanner.Contact> hits = planner.contacts(0, -1.4, 0);
      assertFalse(hits.isEmpty());
      assertTrue(hits.get(0).distance() < 0);

      PlanResult result = planner.plan(PlanRequest.of(JointState.atRest(0.3, 1.0, 0), 0, -1.4, 0));
      assertEquals(PlanResult.Status.GOAL_IN_COLLISION, result.status());
      assertTrue(result.trajectory().isEmpty());
      assertEquals(Double.POSITIVE_INFINITY, result.minDistance());
      assertEquals("", result.closestPair());
    }
  }

  @Test
  void reportsErrorsAsExceptions() {
    // A mistake in the configuration names the field.
    var bad =
        assertThrows(
            IllegalArgumentException.class,
            () -> new TrajectoryPlanner(ArmConfig.fromJson("{\"stages\":[{\"name\":\"a\"}]}")));
    assertTrue(bad.getMessage().contains("stages[0].type"), bad.getMessage());

    TrajectoryPlanner planner = new TrajectoryPlanner(twoStage().build());
    assertThrows(IllegalArgumentException.class, () -> planner.contacts(1));
    assertEquals(
        PlanResult.Status.INVALID_REQUEST,
        planner.plan(PlanRequest.of(JointState.atRest(0.0), 1)).status());

    planner.close();
    planner.close();
    assertThrows(
        IllegalStateException.class,
        () -> planner.plan(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.5, 0.5)));
    assertThrows(
        IllegalStateException.class,
        () -> planner.planAsync(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.5, 0.5)));
  }

  @Test
  void asyncPlansCopyTheRequest() throws Exception {
    try (TrajectoryPlanner planner = new TrajectoryPlanner(twoStage().build())) {
      // Keep the background thread busy, so that the last request is still queued when its arrays
      // change below.
      for (int i = 0; i < 5; i++) {
        planner.planAsync(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.8, 2.0));
      }

      double[] position = {0.1, 0.2};
      double[] velocity = {0.3, 0.4};
      double[] acceleration = {0.5, 0.6};
      double[] goalPosition = {0.5, 1.0};
      double[] goalVelocity = {0.05, 0.06};
      CompletableFuture<PlanResult> pending =
          planner.planAsync(
              PlanRequest.of(new JointState(position, velocity, acceleration), goalPosition)
                  .withGoalVelocity(goalVelocity));
      for (double[] array :
          List.of(position, velocity, acceleration, goalPosition, goalVelocity)) {
        Arrays.fill(array, 0);
      }

      PlanResult result = pending.get(30, TimeUnit.SECONDS);
      assertTrue(result.isSuccess(), result.message());
      Trajectory trajectory = result.trajectory().orElseThrow();
      JointState start = trajectory.sample(0);
      JointState end = trajectory.sample(trajectory.duration());
      assertArrayEquals(new double[] {0.1, 0.2}, start.position(), 1e-9);
      assertArrayEquals(new double[] {0.3, 0.4}, start.velocity(), 1e-9);
      assertArrayEquals(new double[] {0.5, 0.6}, start.acceleration(), 1e-9);
      assertArrayEquals(new double[] {0.5, 1.0}, end.position(), 1e-9);
      assertArrayEquals(new double[] {0.05, 0.06}, end.velocity(), 1e-9);
    }
  }

  /** Largest absolute value of one joint's velocity or acceleration during a motion. */
  private static double peak(Trajectory trajectory, int joint, Function<JointState, double[]> part) {
    double peak = 0;
    for (double time = 0; time < trajectory.duration(); time += 0.001) {
      peak = Math.max(peak, Math.abs(part.apply(trajectory.sample(time))[joint]));
    }
    return peak;
  }

  @Test
  void scalesLimitsAndArrivesMoving() {
    // No motor, so only the limits of 1 m/s and 4 m/s^2 shape the motion.
    ArmConfig config =
        ArmConfig.builder("slide")
            .stage(Stage.linear("slide", 1, 0, 0).limits(0, 2, 1, 4))
            .plannerOption("max_time", 5)
            .build();
    PlanRequest request = PlanRequest.of(JointState.atRest(0.0), 1.5);

    try (TrajectoryPlanner planner = new TrajectoryPlanner(config)) {
      // Reaching past half of the unscaled limit shows that the two scales are not swapped.
      Trajectory slow =
          planner.plan(request.withScaling(0.5, 1)).trajectory().orElseThrow();
      assertEquals(0.5, peak(slow, 0, JointState::velocity), 0.02);
      assertTrue(peak(slow, 0, JointState::acceleration) > 2.5);

      Trajectory gentle =
          planner.plan(request.withScaling(1, 0.5)).trajectory().orElseThrow();
      assertEquals(2, peak(gentle, 0, JointState::acceleration), 0.05);
      assertTrue(peak(gentle, 0, JointState::velocity) > 0.8);

      Trajectory arriving =
          planner.plan(request.withGoalVelocity(0.7)).trajectory().orElseThrow();
      JointState end = arriving.sample(arriving.duration());
      assertArrayEquals(new double[] {1.5}, end.position(), 1e-9);
      assertArrayEquals(new double[] {0.7}, end.velocity(), 1e-9);
    }
  }

  @Test
  void builderWritesEveryField() {
    ArmConfig config =
        ArmConfig.builder("every method")
            .gravity(0.1, 0.2, -9.7)
            .collisionMargin(0.02)
            .onlyExplicitCollisions()
            .ignoreCollision("base/ball", "lift")
            .checkCollision("lift/tube", "world/wall", 0.03)
            .plannerOption("segments", 24)
            .baseShape(Shape.sphere("ball", 5, 6, 7, 0.1))
            .obstacle(Shape.box("wall", 1, 2, 3).at(9, 8, 7, 0.4, 0.5, 0.6))
            .stage(
                Stage.linear("lift", 0, 0, 1)
                    .limits(0, 1, 1.5, 5, 50)
                    .mass(4, 0.01, 0.02, 0.03)
                    .inertia(0.5, 0.6, 0.7)
                    .motor(
                        Motor.preset("neo")
                            .count(2)
                            .gearRatio(8)
                            .drumRadius(0.025)
                            .efficiency(0.9)
                            .rotorInertia(0.001)
                            .maxVoltage(10)
                            .currentLimits(60, 40))
                    .shape(Shape.capsule("tube", 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.05)))
            .stage(Stage.linear("carriage", 0, 0, 1).origin(1, 2, 3).follow("lift", 1.1, 0.12))
            .stage(
                Stage.rotational("arm", 0, 1, 0)
                    .parent("base")
                    .origin(1, 2, 3, 0.1, 0.2, 0.3)
                    .limits(-1, 1, 2, 8)
                    .motor(Motor.custom(2.6, 105, 1.8, 594.4, 11)))
            .build();

    // Every value is different within its field, so a swapped argument shows up here.
    String json = config.toJson();
    for (String expected :
        List.of(
            "\"name\":\"every method\"",
            "\"gravity\":[0.1,0.2,-9.7]",
            "\"margin\":0.02,\"default\":\"none\"",
            "\"ignore\":[[\"base/ball\",\"lift\"]]",
            "\"pairs\":[{\"a\":\"lift/tube\",\"b\":\"world/wall\",\"margin\":0.03}]",
            "\"planner\":{\"segments\":24.0}",
            "\"type\":\"sphere\",\"center\":[5.0,6.0,7.0],\"radius\":0.1",
            "\"type\":\"box\",\"size\":[1.0,2.0,3.0]",
            "\"origin\":{\"xyz\":[9.0,8.0,7.0],\"rpy\":[0.4,0.5,0.6]}",
            "\"type\":\"linear\",\"axis\":[0.0,0.0,1.0]",
            "\"position\":[0.0,1.0],\"velocity\":1.5,\"acceleration\":5.0,\"jerk\":50.0",
            "\"mass\":4.0,\"com\":[0.01,0.02,0.03]",
            "\"inertia\":[0.5,0.6,0.7]",
            "\"type\":\"neo\",\"count\":2,\"gear_ratio\":8.0,\"drum_radius\":0.025",
            "\"efficiency\":0.9,\"rotor_inertia\":0.001,\"max_voltage\":10.0",
            "\"stator_current\":60.0,\"supply_current\":40.0",
            "\"from\":[0.1,0.2,0.3],\"to\":[0.4,0.5,0.6],\"radius\":0.05",
            "\"origin\":{\"xyz\":[1.0,2.0,3.0],\"rpy\":[0.0,0.0,0.0]}",
            "\"follow\":{\"stage\":\"lift\",\"ratio\":1.1,\"offset\":0.12}",
            "\"type\":\"rotational\",\"axis\":[0.0,1.0,0.0]",
            "\"parent\":\"base\"",
            "\"origin\":{\"xyz\":[1.0,2.0,3.0],\"rpy\":[0.1,0.2,0.3]}",
            "\"stall_torque\":2.6,\"stall_current\":105.0,\"free_current\":1.8",
            "\"free_speed\":594.4,\"nominal_voltage\":11.0")) {
      assertTrue(json.contains(expected), expected + " is not in " + json);
    }

    // The native parser rejects unknown fields, so this fails if any key above is misspelled.
    try (TrajectoryPlanner planner = new TrajectoryPlanner(config)) {
      assertEquals(List.of("lift", "arm"), planner.jointNames());
      assertEquals(List.of("world/wall and lift/tube"), planner.collisionPairs());
    }
  }

  @Test
  void collisionRulesChooseThePairs() {
    ArmConfig.Builder builder =
        ArmConfig.builder("rules")
            .baseShape(Shape.box("chassis", 1, 1, 0.1))
            .obstacle(Shape.box("wall", 0.1, 1, 1).at(5, 0, 0, 0, 0, 0))
            .stage(
                Stage.rotational("arm", 0, 1, 0)
                    .limits(-1, 1, 2, 8)
                    .shape(Shape.sphere("tip", 0, 0, 2, 0.1)));
    try (TrajectoryPlanner planner = new TrajectoryPlanner(builder.build())) {
      assertEquals(
          List.of("base/chassis and arm/tip", "world/wall and arm/tip"), planner.collisionPairs());
    }

    builder.ignoreCollision("base", "arm");
    try (TrajectoryPlanner planner = new TrajectoryPlanner(builder.build())) {
      assertEquals(List.of("world/wall and arm/tip"), planner.collisionPairs());
    }

    // A pair listed with checkCollision is checked even though it is ignored above.
    builder.checkCollision("arm/tip", "base/chassis", 0.05);
    try (TrajectoryPlanner planner = new TrajectoryPlanner(builder.build())) {
      assertEquals(
          List.of("base/chassis and arm/tip", "world/wall and arm/tip"), planner.collisionPairs());
    }
  }

  @Test
  void closingWaitsForConcurrentPlans() throws Exception {
    for (int round = 0; round < 10; round++) {
      TrajectoryPlanner planner = new TrajectoryPlanner(twoStage().build());
      List<CompletableFuture<Boolean>> work = new ArrayList<>();
      for (int i = 0; i < 4; i++) {
        double goal = 0.2 + 0.2 * i;
        work.add(
            CompletableFuture.supplyAsync(
                () -> {
                  try {
                    return planner
                        .plan(PlanRequest.of(JointState.atRest(0.0, 0.0), goal, goal))
                        .isSuccess();
                  } catch (IllegalStateException closed) {
                    return true;
                  }
                }));
      }

      // Close during the plans. Each must succeed or throw IllegalStateException.
      CompletableFuture<PlanResult> async =
          planner.planAsync(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.4, 0.4));
      assertTrue(async.get(10, TimeUnit.SECONDS).isSuccess());
      planner.close();
      for (CompletableFuture<Boolean> finished : work) {
        assertTrue(finished.get(10, TimeUnit.SECONDS));
      }
    }
  }
}
